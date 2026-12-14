/* Mednafen - Multi-system Emulator
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 */

/* WonderSwan serial port emulation, ported from upstream comm.cpp.
 *
 * Upstream's optional WonderFence child-process bridge is left out (it is
 * unix-only and non-deterministic). In its place the port joins the link bus a
 * frontend hosts through RETRO_ENVIRONMENT_GET_LINK_INTERFACE, version 1, which
 * is how two WonderSwans are joined by a Communication Cable.
 *
 * WHAT CROSSES. The EXT port is a plain UART, 8N1 at 9600 or 38400 baud, and
 * both ends are the same hardware: no master, no shared clock, each unit shifts
 * its own bytes out at its own rate. So there is one message, a byte, stamped
 * with the tick its stop bit leaves the wire, and the far end latches it at
 * that tick on its own clock. A byte is 10 bit times: 3200 CPU cycles at 9600
 * baud, 800 at 38400.
 *
 * Nothing cabled behaves exactly as before: a transmitted byte completes
 * immediately and raises the serial-send interrupt, and nothing is received.
 *
 * TIME. A tick is a CPU cycle, 3072000 Hz. The CPU is handed its cycles
 * through Comm_Execute, which counts them, so the port's tick is the cycles
 * handed out less what the CPU has still to run (v30mz_ICount, negative by the
 * overshoot of its last instruction). While a port is attached, every
 * retro_run is COMM_SPAN_LINES lines of 256 cycles, whatever LCDVtotal makes
 * a video frame, and the CPU stops at each grant and at each byte's landing. */

#include <string.h>

#include "wswan.h"
#include "interrupt.h"
#include "v30mz.h"
#include "comm.h"
#include <libretro.h>

#include "../state_inline.h"

#define LINK_CLOCK      3072000
#define BYTE_SLOW       3200  /* 10 bits at 9600 baud */
#define BYTE_FAST       800   /* 10 bits at 38400 baud */
#define LINK_SPAN       ((uint64)COMM_SPAN_LINES * 256)

/* The horizon this port promises: the shortest byte. Anything this unit
 * originates lands at least a byte-time after its transmit starts, so the
 * promise is free and delays nothing at either rate. */
#define LINK_HORIZON    BYTE_FAST

#define PENDING_MAX     32

extern retro_log_printf_t log_cb;

static uint8 Control;
static uint8 SendBuf, RecvBuf;
static bool SendLatched, RecvLatched;
static bool Overrun;

/* A byte on its way out, and the tick its stop bit leaves. */
static bool Sending;
static uint64 SendDone;

static const struct retro_link_interface *link_if;
static retro_link_port_t *link_handle;

static uint64 link_sched;     /* ticks handed to the CPU so far */
static uint64 link_local;     /* the local tick last published */
static uint64 link_safe;      /* the promise last published */
static uint64 link_grant;     /* the latest grant, or RETRO_LINK_UNBOUNDED */
static uint64 link_frame_end; /* this retro_run's frame-end tick */
static bool link_in_run;
static bool link_paired;

/* Bytes that crossed since the cable was last seated, for the WARN lines that
 * say so (the frontend drops anything quieter). Logged at 1, 10, 100, ... so a
 * long session costs a handful of lines. */
static uint32 link_rx, link_tx, link_rx_next, link_tx_next;
static uint32 link_ovr, link_ovr_next, link_drop, link_drop_next;

/* Bytes from the far end, held until this unit's clock reaches the tick each
 * lands at. */
static uint64 pending_tick[PENDING_MAX];
static uint8 pending_byte[PENDING_MAX];
static uint32 pending_count;

static const struct retro_link_port_info link_port =
{
   0, RETRO_LINK_PROTOCOL_WS_SIO, "Communication Cable", LINK_CLOCK, 2, 0, 0
};
static const struct retro_link_port_info *const link_ports[] = { &link_port, NULL };

const struct retro_link_port_info *const *Comm_LinkPorts(void)
{
   return link_ports;
}

static uint64 CpuTick(void)
{
   return link_sched - (int64)v30mz_ICount;
}

static uint64 ByteTicks(void)
{
   return (Control & 0x40) ? BYTE_FAST : BYTE_SLOW;
}

static void RefreshPeers(void)
{
   unsigned count = 0;
   int self = link_if->peers(link_handle, &count);

   /* The Communication Cable joins two units. A bus of three is not a cable
    * that exists, so it carries nothing rather than something no real pair of
    * machines could produce. */
   bool paired = self >= 0 && count == 2;

   if (paired != link_paired)
   {
      link_rx = link_tx = 0;
      link_rx_next = link_tx_next = 1;
      link_ovr = link_drop = 0;
      link_ovr_next = link_drop_next = 1;
      if (log_cb)
         log_cb(RETRO_LOG_WARN, "[ws-sio] %s (bus of %u)\n",
               paired ? "cabled" : "uncabled", count);
   }
   link_paired = paired;
}

static void Count(uint32 *n, uint32 *next, const char *what)
{
   if (++*n == *next)
   {
      if (log_cb)
         log_cb(RETRO_LOG_WARN, "[ws-sio] %u bytes %s\n", *n, what);
      *next *= 10;
   }
}

/* Takes every message the latest grant made receivable. */
static void Pump(void)
{
   uint8 buf[4];
   uint64_t tick;
   unsigned from;
   size_t len;

   for (;;)
   {
      len = sizeof(buf);
      if (!link_if->recv_msg(link_handle, &tick, &from, buf, &len))
      {
         if (len == 0)
            break;
         /* Longer than any ws-sio message: not ours, discard it. */
         link_if->recv_msg(link_handle, NULL, NULL, NULL, NULL);
         continue;
      }
      if (len < 1)
         continue;
      if (pending_count >= PENDING_MAX)
      {
         Count(&link_drop, &link_drop_next, "DROPPED, queue full");
         continue;
      }
      {
         unsigned i = pending_count++;
         while (i > 0 && pending_tick[i - 1] > tick)
         {
            pending_tick[i] = pending_tick[i - 1];
            pending_byte[i] = pending_byte[i - 1];
            i--;
         }
         pending_tick[i] = tick;
         pending_byte[i] = buf[0];
      }
   }
}

/* One advance: publish local and the promise, ask for as far as both the
 * promise and the frame end allow, then take what the grant made receivable. */
static void Advance(uint64 local, uint64 safe, uint64 request, bool report)
{
   uint32_t wake = 0;

   if (local < link_local)
      local = link_local;
   if (safe < local)
      safe = local;
   if (safe < link_safe)
      safe = link_safe;
   if (request > safe)
      request = safe;
   if (request > link_frame_end)
      request = link_frame_end;
   if (request < local)
      request = local;

   link_grant = link_if->advance(link_handle, local, safe, request,
         report ? &wake : NULL);
   link_local = local;
   link_safe = safe;

   if (wake & (RETRO_LINK_WAKE_TOPOLOGY | RETRO_LINK_WAKE_DETACHED))
      RefreshPeers();
   Pump();
}

/* The send line is a level: asserted while the port is on and its buffer is
 * empty. */
static void SendLevel(void)
{
   WSwan_InterruptAssert(WSINT_SERIAL_SEND, (Control & 0x80) && !SendLatched);
}

static void Receive(uint8 byte)
{
   if (!(Control & 0x80))
      return;

   if (RecvLatched)
   {
      /* The byte in the buffer is kept; the one behind it is lost. */
      Overrun = true;
      Count(&link_ovr, &link_ovr_next, "lost to overrun");
      return;
   }

   Count(&link_rx, &link_rx_next, "received");
   RecvBuf = byte;
   RecvLatched = true;
   WSwan_InterruptAssert(WSINT_SERIAL_RECV, RecvLatched);
}

/* Latches the bytes whose landing tick the CPU has reached. */
static void ApplyDue(uint64 now)
{
   while (pending_count > 0 && pending_tick[0] <= now)
   {
      uint8 byte = pending_byte[0];
      pending_count--;
      memmove(&pending_tick[0], &pending_tick[1], pending_count * sizeof(pending_tick[0]));
      memmove(&pending_byte[0], &pending_byte[1], pending_count * sizeof(pending_byte[0]));
      if (link_paired)
         Receive(byte);
   }
}

void Comm_SetLinkInterface(const struct retro_link_interface *link)
{
   link_if = link;
}

bool Comm_Linked(void)
{
   return link_handle != NULL;
}

void Comm_LinkStart(void)
{
   if (!link_if || link_handle)
      return;

   link_handle = link_if->attach(0, RETRO_LINK_PROTOCOL_WS_SIO, LINK_CLOCK);
   link_local = link_sched;
   link_safe = link_sched;
   link_grant = RETRO_LINK_UNBOUNDED;
   link_paired = false;
   pending_count = 0;
   if (link_handle)
      RefreshPeers();
}

void Comm_LinkStop(void)
{
   if (link_handle)
      link_if->detach(link_handle);
   link_handle = NULL;
   link_paired = false;
   pending_count = 0;
}

/* The frame-start advance, before anything of this retro_run is emulated. */
void Comm_FrameStart(void)
{
   uint64 base = link_sched;

   if (!link_handle)
      return;

   link_frame_end = base + LINK_SPAN;
   link_in_run = true;
   Advance(base, base + LINK_HORIZON, base + LINK_HORIZON, true);
   ApplyDue(CpuTick());
}

/* The frame-end publish, once the span has run: link_sched is the frame-end
 * tick, whatever the CPU's last instruction ran past it. */
void Comm_FrameEnd(void)
{
   if (!link_handle)
      return;

   Advance(link_frame_end, link_frame_end, link_frame_end, false);
   link_in_run = false;
}

/* Runs the CPU for cycles more, stopping at every grant and at the landing of
 * every byte from the far end. */
void Comm_Execute(int cycles)
{
   uint64 end = link_sched + cycles;

   if (!link_handle || !link_in_run)
   {
      v30mz_execute(cycles);
      link_sched = end;
      return;
   }

   while (link_sched < end)
   {
      uint64 cpu = CpuTick();
      uint64 limit = end;

      if (cpu < end)
      {
         /* At or past the grant: publish the grant as where this unit stands,
          * as the instruction that crossed it counts as stopped there. */
         while (link_grant != RETRO_LINK_UNBOUNDED && cpu >= link_grant)
         {
            uint64 before = link_grant;
            Advance(before, before + LINK_HORIZON, before + LINK_HORIZON, false);
            if (link_grant != RETRO_LINK_UNBOUNDED && link_grant <= before)
               break;
         }
         ApplyDue(cpu);
         if (link_grant != RETRO_LINK_UNBOUNDED && link_grant < limit && link_grant > cpu)
            limit = link_grant;
         if (pending_count > 0 && pending_tick[0] < limit && pending_tick[0] > cpu)
            limit = pending_tick[0];
      }

      v30mz_execute((int)(limit - link_sched));
      link_sched = limit;
   }

   ApplyDue(CpuTick());
}

void Comm_Reset(void)
{
   SendBuf = 0x00;
   RecvBuf = 0x00;

   SendLatched = false;
   RecvLatched = false;
   Overrun = false;
   Sending = false;

   Control = 0x00;
   SendLevel();

   /* The link clock is NOT reset: a reset machine is still on the same cable,
    * and its ticks never go backwards. */

   WSwan_InterruptAssert(WSINT_SERIAL_RECV, RecvLatched);
}

/* Called once per scanline from wsExecuteLine(), before the line runs. */
void Comm_Process(void)
{
   uint64 now = CpuTick();

   if (link_handle)
      ApplyDue(now);

   if (!(Control & 0x80))
      return;

   if (SendLatched && !Sending)
   {
      if (!link_paired || !link_in_run)
      {
         /* No cable; the byte leaves the shift register immediately. */
         SendLatched = false;
         SendLevel();
         return;
      }

      Sending = true;
      SendDone = now + ByteTicks();
      if (SendDone < link_safe)
         SendDone = link_safe;
      link_if->send_msg(link_handle, SendDone, RETRO_LINK_BROADCAST, &SendBuf, 1);
      Count(&link_tx, &link_tx_next, "sent");
   }

   if (Sending && now >= SendDone)
   {
      Sending = false;
      SendLatched = false;
      SendLevel();
   }
}

uint8 Comm_Read(uint8 A)
{
   if(A == 0xB1)
   {
      RecvLatched = false;
      WSwan_InterruptAssert(WSINT_SERIAL_RECV, RecvLatched);

      return(RecvBuf);
   }
   else if(A == 0xB3)
   {
      uint8 ret = Control & 0xF0;

      if((Control & 0x80) && !SendLatched)
         ret |= 0x4;

      if(Overrun)
         ret |= 0x2;

      if(RecvLatched)
         ret |= 0x1;

      return(ret);
   }

   return(0x00);
}

void Comm_Write(uint8 A, uint8 V)
{
   if(A == 0xB1)
   {
      if((Control & 0x80) && !SendLatched)
      {
         SendBuf = V;
         SendLatched = true;
         SendLevel();
      }
   }
   else if(A == 0xB3)
   {
      /* Bit 5 clears the overrun flag. */
      if(V & 0x20)
         Overrun = false;
      /* Switching the port off empties it. Games reset the port to flush it
       * before a handshake, and a byte left over from before the reset is read
       * as the answer to the next one. */
      if(!(V & 0x80))
      {
         RecvLatched = false;
         Overrun = false;
         WSwan_InterruptAssert(WSINT_SERIAL_RECV, RecvLatched);
      }
      Control = V & 0xF0;
      SendLevel();
   }
}

int Comm_StateAction(StateMem *sm, int load, int data_only)
{
   /* LinkVer 1 holds the link clock and the bytes not yet landed. A state from
    * before it has only SendLeft, the time a byte in flight had left, and keeps
    * this session's clock. */
   uint8 LinkVer = 1;
   uint32 SendLeft = (Sending && SendDone > link_sched) ? (uint32)(SendDone - link_sched) : 0;
   uint64 LinkNow = link_sched, LinkLocal = link_local, LinkSafe = link_safe;
   uint64 LinkSendDone = SendDone;
   bool LinkPaired = link_paired;
   uint32 PendN = pending_count;

   SFORMAT StateRegs[] =
   {
      SFVARN(SendBuf, "SendBuf"),
      SFVARN(RecvBuf, "RecvBuf"),

      SFVARN_BOOL(SendLatched, "SendLatched"),
      SFVARN_BOOL(RecvLatched, "RecvLatched"),

      SFVARN(Control, "Control"),

      SFVARN_BOOL(Overrun, "Overrun"),
      SFVARN_BOOL(Sending, "Sending"),
      SFVARN(SendLeft, "SendLeft"),

      SFVARN(LinkVer, "LinkVer"),
      SFVARN(LinkNow, "LinkNow"),
      SFVARN(LinkLocal, "LinkLocal"),
      SFVARN(LinkSafe, "LinkSafe"),
      SFVARN(LinkSendDone, "LinkSendDone"),
      SFVARN_BOOL(LinkPaired, "LinkPaired"),
      SFVARN(PendN, "PendN"),
      SFARRAY64N(pending_tick, PENDING_MAX, "PendTick"),
      SFARRAYN(pending_byte, PENDING_MAX, "PendByte"),
      { 0, 0, 0, 0 }
   };

   if (load)
      LinkVer = 0;
   else if (pending_count < PENDING_MAX)
   {
      /* Slots past the queue are saved as zeros, not as stale bytes. */
      memset(&pending_tick[pending_count], 0, (PENDING_MAX - pending_count) * sizeof(pending_tick[0]));
      memset(&pending_byte[pending_count], 0, PENDING_MAX - pending_count);
   }

   if(!MDFNSS_StateAction(sm, load, data_only, StateRegs, "COMM", false))
      return 0;

   if(load)
   {
      if (LinkVer >= 1)
      {
         link_sched = LinkNow;
         link_local = LinkLocal;
         link_safe = LinkSafe;
         SendDone = LinkSendDone;
         link_paired = LinkPaired;
         pending_count = PendN > PENDING_MAX ? PENDING_MAX : PendN;
      }
      else
      {
         SendDone = link_sched + SendLeft;
         pending_count = 0;
      }
      link_grant = RETRO_LINK_UNBOUNDED;
      link_in_run = false;
      WSwan_InterruptAssert(WSINT_SERIAL_RECV, RecvLatched);
      SendLevel();
   }

   return 1;
}

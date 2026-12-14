#ifndef __WSWAN_COMM_H
#define __WSWAN_COMM_H

#include "../mednafen-types.h"
#include "../state.h"

#ifdef __cplusplus
extern "C" {
#endif

void Comm_Reset(void);
void Comm_Process(void);
uint8 Comm_Read(uint8 A);
void Comm_Write(uint8 A, uint8 V);
int Comm_StateAction(StateMem *sm, int load, int data_only);

/* Lines of 256 cycles in every retro_run while a link port is attached:
 * 40704 ticks of the 3072000 Hz port clock, LCDVtotal's default frame. */
#define COMM_SPAN_LINES 159

struct retro_link_interface;
struct retro_link_port_info;
void Comm_SetLinkInterface(const struct retro_link_interface *link);
const struct retro_link_port_info *const *Comm_LinkPorts(void);
void Comm_LinkStart(void);
void Comm_LinkStop(void);
bool Comm_Linked(void);
void Comm_FrameStart(void);
void Comm_FrameEnd(void);
void Comm_Execute(int cycles);

#ifdef __cplusplus
}
#endif

#endif

#ifndef __COMM_H__
#define __COMM_H__

#include <stdint.h>
#include <stdio.h>
void COMM_Init(void);
void COMM_Process(void);
void comm_send_frame(uint8_t cmd, uint8_t *data, uint8_t len);
void comm_send_response(void);


#endif /* __COMM_H__ */

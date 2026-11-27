#ifndef UART_H
#define UART_H

#include <stdint.h>

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#define BAUDRATE 9600
#define BAUD_PRESCALLER (((F_CPU / (BAUDRATE * 16UL))) - 1)

void init_usart(void);
void USART_send(unsigned char data);
void USART_send_string(const char *str);
unsigned char USART_receive(void);
void USART_read_string(char *array, uint8_t bufsize);

// Formats and sends "CAPTURE,<ldr>,<battery>\n" to the ESP32-S3
void USART_send_capture_request(uint16_t ldr, uint16_t battery);

#endif
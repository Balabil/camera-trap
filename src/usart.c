#include "usart.h"
#include <avr/io.h>
#include <stdio.h>

void init_usart(void)
{
    UBRR0H = (uint8_t)(BAUD_PRESCALLER >> 8); // Set baud rate
    UBRR0L = (uint8_t)(BAUD_PRESCALLER);
    UCSR0B = (1 << RXEN0) | (1 << TXEN0);     // Enable receiver and transmitter
    UCSR0C = (3 << UCSZ00);                   // 8-bit data, 1 stop bit, no parity
}

void USART_send(unsigned char data)
{
    while (!(UCSR0A & (1 << UDRE0)));         // Wait until transmit buffer is empty
    UDR0 = data;                              // Put data into buffer to send
}

void USART_send_string(const char *str)
{
    while (*str != '\0')
    {
        USART_send(*str);
        str++;
    }
}

unsigned char USART_receive(void)
{
    while (!(UCSR0A & (1 << RXC0)));          // Wait for data to be received
    return UDR0;                              // Read data from UDR
}

void USART_read_string(char *array, uint8_t bufsize)
{
    uint8_t i = 0;
    char c;

    // Receive characters until newline or buffer limit
    while (i < bufsize - 1)
    {
        c = USART_receive();
        if (c == '\n' || c == '\r')
        {
            break;
        }
        array[i++] = c;
    }

    array[i] = '\0';
}

void USART_send_capture_request(uint16_t ldr, uint16_t battery)
{
    char buffer[32];
    snprintf(buffer, sizeof(buffer), "CAPTURE,%u,%u\n", ldr, battery);
    USART_send_string(buffer);
}
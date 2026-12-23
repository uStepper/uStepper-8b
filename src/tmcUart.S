/********************************************************************************************
 * File:        /tmcUart.S
 * Project:     uStepper 8b (compatible with uStepper S-lite)
 * Description: Cycle-exact software UART for the TMC22xx PDN_UART single-wire interface.
 *              ATmega328PB @ 16 MHz, bit time 49 cycles (~326.5 kbit/s).
 *              The TMC2209 accepts 9.6..500 kbit/s (max fCLK/16); 326 kbit/s is well
 *              inside the range and keeps both bit values exactly the same length.
 *
 *              The caller must have global interrupts disabled while a datagram is
 *              transferred (the TMC UART aborts a frame when a pause exceeds 63 bit
 *              times).
 *
 * (C) uStepper ApS - www.ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International.
 ********************************************************************************************/

.global tmc_uart_send_byte
.global tmc_uart_read_byte

.section .text

; ---------------------------------------------------------------------------
; void tmc_uart_send_byte(uint8_t value)
;   r24 = value
; Uses PORTC (I/O 0x08), TX pin = PC3. Preserves PORTC bit 3 state as high.
; Call-clobbered registers only (r18, r19, r20, r24, r25, r26).
; ---------------------------------------------------------------------------
tmc_uart_send_byte:
    in   r20, 0x08              ; PORTC
    andi r20, 0xF7              ; clear PC3 (base = all bits except TX)
    ldi  r18, 8                 ; 8 data bits

    ; Start bit (low). Total start bit = 49 cycles:
    ; out(1) + delay(41) + prebit(7) = 49
    out  0x08, r20
    ldi  r19, 13
1:  dec  r19
    brne 1b
    nop
    nop

bit_loop:
    ; pre-bit: compute TX bit (7 cycles)
    mov  r26, r20
    mov  r25, r24
    andi r25, 0x01
    lsl  r25
    lsl  r25
    lsl  r25
    or   r26, r25
    out  0x08, r26              ; drive data bit (edge)

    lsr  r24

    ; Bit length = out(1) + lsr(1) + delay(37) + dec(1) + brne(2) + prebit(7) = 49
    ldi  r19, 12
2:  dec  r19
    brne 2b
    nop

    dec  r18
    brne bit_loop

    ; Stop bit (high), held for one full bit time (49 cycles)
    ori  r20, 0x08
    out  0x08, r20
    ldi  r19, 16
3:  dec  r19
    brne 3b
    ret

; ---------------------------------------------------------------------------
; int16_t tmc_uart_read_byte(void)
;   returns 0..255 in r24 (r25 = 0), or 0xFFFF on start-bit timeout.
;   Reads PINC (I/O 0x06), RX pin = PC2.
;   Waits for a start bit, samples 8 LSB-first bits at bit centres.
; Call-clobbered registers only (r18, r19, r22, r23, r24, r25).
; ---------------------------------------------------------------------------
tmc_uart_read_byte:
    ldi  r22, 0x00
    ldi  r23, 0x02              ; 512 polls, ~0.2 ms timeout

wait_start:
    sbis 0x06, 2                ; skip next if PC2 is high (idle)
    rjmp start_found            ; PC2 low -> start bit
    subi r22, 0x01
    sbci r23, 0x00
    brne wait_start

    ; timeout
    ldi  r24, 0xFF
    ldi  r25, 0xFF
    ret

start_found:
    ; Sample bit 0 at centre (1.5 bit times after start edge).
    ; Detection latency is ~3 cycles; 70 nops puts the sample at ~73 cycles.
    .rept 70
    nop
    .endr

    clr  r24
    ldi  r18, 8

sample_loop:
    in   r25, 0x06              ; PINC
    andi r25, 0x04              ; isolate PC2
    lsr  r25
    lsr  r25
    lsr  r25                    ; C = PC2
    ror  r24                    ; shift in LSB first (after 8 bits result is aligned)

    ; sample-to-sample = in(1)+andi(1)+3*lsr(3)+ror(1)+ldi(1)+delay(39)+nop(1)+dec(1)+brne(2) = 49
    ldi  r19, 13
4:  dec  r19
    brne 4b
    nop

    dec  r18
    brne sample_loop

    ldi  r25, 0x00
    ret

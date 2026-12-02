.syntax unified
.cpu cortex-m3
.thumb
.section .isr_vector,"a",%progbits
.word 0x20001000,0x08007801
.rept 49
.word Default_Handler
.endr
.section .text.Reset_Handler,"ax",%progbits
.global Reset_Handler
.type Reset_Handler,%function
Reset_Handler:
 cpsid i
 ldr r0,=0x20001000
 mov sp,r0
 bl pv_gate_off
 ldr r0,=_sidata
 ldr r1,=_sdata
 ldr r2,=_edata
1: cmp r1,r2
 bcs 2f
 ldr r3,[r0],#4
 str r3,[r1],#4
 b 1b
2: ldr r1,=_sbss
 ldr r2,=_ebss
 movs r3,#0
3: cmp r1,r2
 bcs 4f
 str r3,[r1],#4
 b 3b
4: bl SystemInit
 bl main
 b .
.section .text.Default_Handler,"ax",%progbits
.type Default_Handler,%function
Default_Handler:
 b .

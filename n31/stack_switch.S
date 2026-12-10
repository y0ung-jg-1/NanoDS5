.syntax unified
.cpu cortex-a5
.thumb
.text
.global n31_stack_switch
.thumb_func
n31_stack_switch:
    push {r3-r11,lr}
    str sp,[r0]
    mov sp,r1
    pop {r3-r11,pc}

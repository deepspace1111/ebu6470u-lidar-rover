                PRESERVE8
                THUMB
                AREA    |.text|, CODE, READONLY

                IMPORT  block4_motor_hold_low
                IMPORT  SystemInit
                IMPORT  __main

; Overrides the weak reset handler in the shared STM32 startup file.
Reset_Handler   PROC
                EXPORT  Reset_Handler
                BL      block4_motor_hold_low
                LDR     R0, =SystemInit
                BLX     R0
                LDR     R0, =__main
                BX      R0
                ENDP
                END

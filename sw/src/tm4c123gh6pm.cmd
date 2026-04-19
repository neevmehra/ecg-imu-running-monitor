// tm4c123gh6pm.cmd
// TI ARM Linker Command File for TM4C123GH6PM
// Flash: 256 KB @ 0x00000000
// SRAM:   32 KB @ 0x20000000

--retain=g_pfnVectors
--heap_size=0
--stack_size=512

-e ResetISR

MEMORY
{
    FLASH (RX) : origin = 0x00000000, length = 0x00040000
    SRAM (RWX) : origin = 0x20000000, length = 0x00008000
}

SECTIONS
{
    .intvecs    :   > 0x00000000
    .text       :   > FLASH
    .const      :   > FLASH
    .cinit      :   > FLASH
    .pinit      :   > FLASH
    .init_array :   > FLASH

    .vtable     :   > 0x20000000
    .data       :   > SRAM
    .bss        :   > SRAM
    .sysmem     :   > SRAM
    .stack      :   > SRAM(HIGH)

    __STACK_TOP = __stack + 512;
}

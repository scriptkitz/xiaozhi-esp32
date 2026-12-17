/*
 * Linker script for Talking Tom V27 Sonix SNC73200 TOMX v3.1 C Extension
 * Mapped into CPU 0x10023000..0x10025FFF (Flash 0xB4000..0xB6FFF in Primary Slot 2)
 */

MEMORY
{
    EXT_ROM (rx) : ORIGIN = 0x10023000, LENGTH = 0x3000
}

SECTIONS
{
    .ext_set_bri 0x10023000 : {
        KEEP(*(.ext_set_bri))
    } > EXT_ROM

    .text : {
        *(.text*)
        *(.rodata*)
    } > EXT_ROM

    /DISCARD/ : {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment*)
        *(.note*)
    }
}

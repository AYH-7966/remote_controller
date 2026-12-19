ENTRY(Reset_Handler)

MEMORY
{
    /* The last four 1 KiB pages store the CAN FD base ID and calibration. */
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 124K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 32K
}

__initial_sp = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    .isr_vector ORIGIN(FLASH) :
    {
        KEEP(*(.isr_vector))
    } > FLASH

    .text :
    {
        *(.text .text.*)
        *(.rodata .rodata.*)
        *(.ARM.extab*)
        . = ALIGN(4);
    } > FLASH

    .ARM.exidx :
    {
        *(.ARM.exidx*)
    } > FLASH

    .data : ALIGN(4)
    {
        _sdata = .;
        *(.data .data.*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT> FLASH
    _sidata = LOADADDR(.data);

    .bss (NOLOAD) : ALIGN(4)
    {
        _sbss = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    /* Preserve the Keil project's 2 KiB heap and 2 KiB minimum stack. */
    .heap (NOLOAD) : ALIGN(8)
    {
        __heap_base = .;
        . += 0x800;
        __heap_limit = .;
    } > RAM
    ASSERT(__heap_limit <= __initial_sp - 0x800, "Insufficient RAM for the stack")
}

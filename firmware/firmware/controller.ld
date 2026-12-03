ENTRY(Reset_Handler)
MEMORY {
    FLASH (rx) : ORIGIN = 0x08004000, LENGTH = 40K
    RAM (rw) : ORIGIN = 0x20000200, LENGTH = 7680
}
_estack = 0x20002000;
SECTIONS {
    .vectors ORIGIN(FLASH) : ALIGN(256) { KEEP(*(.vectors)) } > FLASH
    .devcfg : { KEEP(*(.devcfg)) } > FLASH
    .text : ALIGN(4) {
        /* The small gaps set where the following code and tables start
         * within the STM32G030's 64-bit flash lines (tick time). */
        *app.o(.text*)
        . += 4;
        *bridge.o(.text.outputs_off .text.poll_breaks .text.timer_configuration_matches
                  .text.gpio_mode .text.bridge_early_off .text.bridge_disable
                  .text.fail.* .text.bridge_init)
        . += 4;
        *(EXCLUDE_FILE (*observability.o *platform.o *protocol.o *sensing.o
                        *startup.o *torque.o *xl330_calibration.o *libgcc.a:*) .text*)
        . += 4;
        *(EXCLUDE_FILE (*sensing.o *startup.o *torque.o *xl330_calibration.o *libgcc.a:*) .text*)
        *sensing.o(.text.[!s]* .text.sensing_init)
        . += 4;
        *(EXCLUDE_FILE (*xl330_calibration.o *libgcc.a:*) .text*)
        *xl330_calibration.o(.text.xl330_calibration_load_zeroed_page)
        . += 4;
        *(EXCLUDE_FILE (*libgcc.a:*) .text*)
        *libgcc.a:_thumb1_case_u?i.o(.text*) *libgcc.a:_udivsi3.o(.text*)
        *libgcc.a:_dvmd_tls.o(.text*) *libgcc.a:_ashrdi3.o(.text*)
        /* Fixed 16-byte gaps before and after the remaining code. */
        . += 16;
        *(.text*)
        . += 16;
        *app.o(.rodata*)
        . += 12;
        *(.rodata*) . = ALIGN(4);
    } > FLASH
    .ARM.extab : ALIGN(4) { *(.ARM.extab*) } > FLASH
    .ARM.exidx : ALIGN(4) { *(.ARM.exidx*) } > FLASH
    .data : ALIGN(4) {
        _sdata = .; *(.data*) . = ALIGN(4); _edata = .;
    } > RAM AT> FLASH
    _sidata = LOADADDR(.data);
    .bss (NOLOAD) : ALIGN(4) {
        _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .;
    } > RAM
    /DISCARD/ : { *(.comment*) *(.note*) *(.ARM.attributes*) }
    ASSERT(SIZEOF(.vectors) == 192, "48 vector entries required")
    ASSERT(ADDR(.devcfg) == 0x080040C0 && SIZEOF(.devcfg) == 32, "FW231 device block must be 32 B at 0x080040C0")
    ASSERT(_ebss <= 0x200017C0, "Reserve retained trace at17C0..17FF and2KiB stack")
    ASSERT(LOADADDR(.data) + SIZEOF(.data) <= 0x0800E000, "Image reaches preserved calibration pages")
}

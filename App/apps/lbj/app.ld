/* LBJ RX paged overlay link script.
 *
 * The root (receiver, decoder, keys) runs from the start of the 4 KiB overlay;
 * the drawing leaves are copied into a window at the end of it, one at a time
 * (leaf_load).  Same model as App/apps/broadcast/app.ld.
 *
 * Root + the loaded leaf must fit the 4 KiB overlay: the window size is passed
 * from build.sh, which also packs the leaves for the installer's page map. */
APP_VMA       = DEFINED(APP_VMA) ? APP_VMA : 0x20000280;
APP_LENGTH    = 0x1000;
LEAF_WIN_SIZE = DEFINED(LEAF_WIN_SIZE) ? LEAF_WIN_SIZE : 0x400;
LEAF_WIN_VMA  = APP_VMA + APP_LENGTH - LEAF_WIN_SIZE;

ENTRY(app_main)

MEMORY { APP (rwx) : ORIGIN = APP_VMA, LENGTH = APP_LENGTH }

SECTIONS {
    .app APP_VMA : {
        KEEP(*(.text.entry))
        EXCLUDE_FILE(*leaf*.o) *(.text .text.*)
        EXCLUDE_FILE(*leaf*.o) *(.rodata .rodata.*)
        . = ALIGN(4);
        *(.data .data.*)
        . = ALIGN(4);
        *(.bss .bss.* COMMON)
        . = ALIGN(4);
    } > APP

    __app_end = .;
    ASSERT(__app_end <= LEAF_WIN_VMA, "LBJ RX root overlaps the leaf window")
    ASSERT(LEAF_WIN_SIZE % 4 == 0, "LEAF_WIN_SIZE must be a multiple of 4")

    OVERLAY LEAF_WIN_VMA : NOCROSSREFS {
        .leaf0 { *leaf0.o(.text .text.* .rodata .rodata.*) }
        .leaf1 { *leaf1.o(.text .text.* .rodata .rodata.*) }
    } > APP

    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) *(.eh_frame*) *(.comment) *(.note.*) }
}

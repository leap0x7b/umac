        /* Replacement paravirt Sony driver stubs
         *
         * This is the Basilisk "sony_driver" from the binary code in rom_patches.cpp,
         * except instead of using custom opcodes this driver stores magic values
         * to a magic address.
         *
         * The original code:   Basilisk II (C) Christian Bauer
         * Extensions:          Copyright 2024 Matt Evans
         *
         * GPLv2
         */

#define SONY_REF_NUM            -5
#define SONY_STATUS_SIZE        30
#define SONY_ICON_SIZE          258
#define SONY_NUM_DRIVES         2       /* Keep in sync with DISC_NUM_DRIVES */

        .org 0
        .globl _start
_start:
        .globl header
header:
        .word 0x6f00            // flags
        .word 0                 // ticks between actions
        .word 0                 // desk accessory event mask
        .word 0                 // menu ID
        .word open
        .word prime
        .word control
        .word status
        .word close
name:
        .byte 5
        .ascii ".Sony"

open:
        // Open()
        // Allocate drive status block and pass to Open routine:
        movem.l %a0-%a1, -(%sp)
        move.w  #(SONY_STATUS_SIZE * SONY_NUM_DRIVES + SONY_ICON_SIZE * 2), %d0
        .word   0xa71e                          // NewPtrSysClear
        move.l  %a0, %a2
        movem.l (%sp)+, %a0-%a1
        cmp.l   #0, %a2
        beq     2f                              // lolfail

        move.l  (faulting_address), %a3
        move.b  #0, (%a3)                       // Fault! Open: op 0

        // Add both drive queue entries.  The status records are
        // contiguous, SONY_STATUS_SIZE bytes apart.
        move.l  #(0x00010000 + (0xffff & SONY_REF_NUM)), %d0
        move.l  %a2, %a0
        add.l   #6, %a0
        .word   0xa04e                          // AddDrive, drive 1

        move.l  #(0x00020000 + (0xffff & SONY_REF_NUM)), %d0
        move.l  %a2, %a0
        add.l   #(6 + SONY_STATUS_SIZE), %a0
        .word   0xa04e                          // AddDrive, drive 2
1:      rts
2:      moveq   #-23, %d0
        rts

prime:
        // Prime()
        move.l  (faulting_address), %a2
        move.b  #1, (%a2)                       // Prime: op 1
        bra.b   IOReturn

control:
        // Control()
        move.l  (faulting_address), %a2
        move.b  #2, (%a2)                       // Control: op 2

        // For accRun (csCode 65), a positive host return is the
        // drive number of newly inserted media.  Post a disk event
        // so the Finder mounts it.
        cmp.w   #65, 0x1a(%a0)
        bne.b   1f
        tst.w   %d0
        ble.b   1f
        movem.l %d0-%d1/%a0, -(%sp)
        move.w  %d0, %d1
        ext.l   %d1
        movea.l #7, %a0                         // diskEvt
        move.l  %d1, %d0                        // event message = drive num
        .word   0xa02f                          // PostEvent
        movem.l (%sp)+, %d0-%d1/%a0
        moveq   #0, %d0
1:      cmp.w   #1, 0x1a(%a0)
        bne.b   IOReturn
        rts

status:
        // Status()
        move.l  (faulting_address), %a2
        move.b  #3, (%a2)                       // Status: op 3
        // Fall through

IOReturn:
        // IOReturn
        move.w  6(%a0),%d1                      // IO trap?
        btst    #9,%d1                          // Test queue bit
        beq.b   1f
        tst.w   %d0                             // Not queued; test async result
        ble.b   2f
        clr.w   %d0                             // In progress
2:      move.w  %d0, 0x10(%a0)                  // ImmedRTS
        rts
1:      tst.w   %d0                             // Queued
        ble.b   3f
        clr.w   %d0
        rts
3:      move.l  0x8fc,-(%sp)                    // IODone vector
        rts

close:
        // Close()
        moveq   #-24, %d0                       // closErr
        rts

        .balign 4
faulting_address:
        .long   0

# UART DMA completion guard

`USART1_IRQHandler` clears TC on every TC interrupt, but only returns to RX and
marks the reply complete when the TX DMA remaining count is zero. A delayed
idle TC while bytes remain therefore cannot abort transmission or hold the
interrupt active. Runtime control equations and the firmware version are unchanged.

`firmware/tests/test_reference_tx_completion.py RELEASE SP4_SLOT` executes the
actual reset, parser, foreground dispatch and UART ISR. Its peripheral model
injects idle TC after the startup clear and before TCIE, then another TC with one
DMA byte remaining, and finally TC with zero remaining. It sends each following
request before foreground work consumes the preceding `tx_done`.

The frozen 0.5.5 ELF `e13770e080bc47ed995c61917ba5ba2ed367e0eb7c46f870778a127d3dcb5c2d`
fails because the premature TC disables TE. Relinking only the changed app object
against that release produced diagnostic ELF
`74129ff857d1231a10467a987313c38c3ce5fa73e5adc96df5a7d8f14f5b6a7b`.
FW1, A2, A1, A3 and repeated FW1 replies were respectively 50, 6, 38, 126 and
50 bytes; all checksums passed and the 120 A3 payload bytes matched Flash.
All ten premature events preserved TX and cleared TC; all five final events
restored RX. The real application linker accepted 25,468 Flash bytes, eight
more than the baseline, with unchanged static RAM.

The diagnostic artifact retains the baseline identity and is not a release.
Readiness, DMA progress and TC are explicit emulation inputs. These results do
not establish electrical timing or identify the cause of the physical 0.5.5
communication failure. The independent hardware checkpoint investigation is
still required.

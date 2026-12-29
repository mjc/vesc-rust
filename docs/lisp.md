# Interactive LispBM

Open a prompt on a USB controller with `cargo vescpkg lisp --usb`. For a
specific serial port or BLE peripheral, use one of these commands.

```sh
cargo vescpkg lisp --port /dev/ttyACM0
cargo vescpkg lisp --device "VESC BLE UART"
```

The [usual device selectors](cargo-vescpkg-command.md#device-selection)
also work here. Check which controller you selected before typing. Expressions
run **on the controller** and can change its state. Firmware can start the
LispBM runtime when it receives a command.

The controller firmware must accept LispBM REPL commands
(`COMM_LISP_REPL_CMD`, 138) and return printed output through
`COMM_LISP_PRINT` (135). The prompt uses the firmware's result marker to
tell a return value from other printed output.

Enter one expression per line. Try this arithmetic expression.

```text
lisp> (+ 40 2)
> 42
```

The session stays open until EOF (Ctrl-D on Unix), a transport error or a
timeout. Each line can contain up to 500 UTF-8 bytes. The prompt waits for
the firmware's `> ` result marker. Special commands such as `:info` have no
marker, so the prompt returns after half a second without further output.
Firmware with a custom print prefix may need that prefix cleared to recognize
results. The client spaces submissions to accommodate the firmware's 500 ms
REPL guard.

The default timeout is 10 seconds. Set `--timeout-ms` to a value from 1
through 60000 to adjust it. A missing reply leaves the outcome unknown.
The client never retries an expression automatically.

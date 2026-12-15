# Native controller examples

The plugin ABI is in `../../duck-control/include/duckctrl_plugin.h`. From this directory,
`cc -shared -fPIC -O2 -I../../duck-control/include hold_plugin.c -o hold_plugin.so`
builds a measured-pose hold. The Rust example is in `../rust-sine-plugin` and builds with
`cargo build --release --manifest-path ../rust-sine-plugin/Cargo.toml`.

These examples exercise the loader API in `duck-control`; **robotd does not yet expose
plugin loading or select these controllers**. Do not deploy the examples to a robot as
an operational controller.

`create` may allocate; `step` must not allocate, block, perform IO, call robotd, unwind,
or retain state/output pointers after returning. Rust plugins must catch panics inside
the plugin before crossing the C ABI. A C abort, native fault, Rust abort or infinite
loop takes down or hangs the daemon; an in-process time budget only detects a slow
callback after it returns. Use an external process for fault isolation or a hard deadline.

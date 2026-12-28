# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

The project guide (commands, architecture, hardware gotchas) lives in AGENTS.md and is shared with other agents. Keep it as the single source of truth and edit it there, not here.

@AGENTS.md

## Additions not covered in AGENTS.md

- `cpe_patch_test/` uses a different SDK than `cpe_patch_compiler/` (7_41_00_17): its Makefile prefers `simplelink_cc13xx_cc26xx_sdk_8_31_00_11` if installed, else `SIMPLELINK_SDK_PATH` (default `8_31_00_17`). Override on the command line: `make SIMPLELINK_SDK_PATH=/path/to/sdk`.
- `cpe_patch_test/Makefile` also has a `debug-openocd` target (starts OpenOCD for GDB attach) alongside `flash` / `flash-openocd`.
- `topsm_dis.py` defaults the base address to 0x21008000 (MCE). Pass `0x2100C000` for RFE binaries.
- `cpe_patch_test/*.out` and `*.hex` are gitignored build outputs too.

# Task 4 — CCSDS-compliant telecommand CLTU generator

Team-mate's deliverable, integrated into the project and the mission console.

| Part | Where |
|---|---|
| C++ generator (CLI, interactive menu, decode, vector verification, unit tests) | `cltu_generator/` — `cmake -S cltu_generator -B cltu_generator/build && cmake --build cltu_generator/build` |
| Browser console (encode with every stage in hex/binary, decode with BCH error correction, self-test) | `web/cltu_console.html` — also the GS **Task 4** page |
| Independent Python reference (used to cross-check) | `reference_python/` |

Chain: PUS TC packet → TC Transfer Frame (SCID, VCID, FSN, bypass/control flags, segment header, FECF) →
CCSDS TC randomizer → BCH(63,56) codeblocks (0x55 fill) → `EB 90` + codeblocks + `C5 C5 C5 C5 C5 C5 C5 79`.

## Integration changes (the team-mate's original is unchanged in their own repository)
* **Randomizer corrected.** The tool generated the CCSDS 131.0 **TM** randomizer
  (h(x)=x⁸+x⁷+x⁵+x³+1, `FF 48 0E C0 9A 0D 70 BC…`). A CLTU uses the CCSDS 231.0-B-4 §6 **TC**
  randomizer, h(x)=x⁸+x⁶+x⁴+x³+x²+x+1, preset to all ones: `FF 39 9E 5A 68 E9 06 F5…`. Its own self-test
  passed only because the expected value had been written from the same sequence. Fixed in
  `randomizer.cpp`, `tests.cpp`, `sample_vectors.txt` and the console; every randomized CLTU changes.
* `main.cpp` lacked `#include <algorithm>` (builds on MSVC, not GCC).
* Console accepts `?packet=<hex>&scid=` so the GS opens it with a real spacecraft telecommand.

## Verification
* C++ unit tests: **29/29**; reference vectors `sample_vectors.txt`: **3/3**; console self-test: **12/12**.
* Cross-check: 24 CLTUs built from the spacecraft's real TC packets (random SCID/VCID/FSN/bypass/randomize)
  are **byte-identical** between this tool and the Task 6 client's encoder (`Task06_.../gs/tc_processing.py`).
* Still to do on the day: add the organisers' reference CLTUs to `sample_vectors.txt` and run
  `cltu_cli verify sample_vectors.txt` (or **Run verification** on the GS Task 4 page).

## Merged into the telecommand path (8 Oct)
The CLTU chain is now part of the spacecraft uplink, not a side tool:
* **Ground:** on the OBC bench links the GS sends every telecommand as a CLTU (`TCCLTU:` lines; SCID 0x123,
  VC 0, BD frames, segment header, FECF, randomized) — the same encoder as the Task 6 client, byte-identical to
  this generator. The Task 4 page opens any uplinked command in the console.
* **Spacecraft:** `OBC_Firmware/main/cltu_rx.c` decodes it (EB 90 start, BCH(63,56) single-error correction,
  TC de-randomizer, frame version/SCID/length/FECF, segment header) and passes the PUS packet to the normal
  TC dispatch; failures raise event TC_REJECTED (p1 = 0xC000 | reason). Host test 529/529; on the real ESP32
  a 1-bit error is corrected and executed, 2-bit errors and a wrong SCID are rejected.
* The flight radio chain (Heltec + ESP-NOW) still carries bare PUS packets; CLTU framing there is a possible
  next step, not done.

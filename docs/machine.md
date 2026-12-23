# Development machine

Checked 2026-12-23.

| Part | Value | Note |
|---|---|---|
| CPU | Ryzen 7 5700, 8 cores, 16 threads | enough |
| GPU | RTX 5060, 8 GB | shared with other work on this PC |
| RAM | 24 GB, Docker limited to 11.6 GB | the main limit on parallel simulations |
| System | Windows 11 Pro, WSL 3.0, Docker 29.9 | everything runs in containers |

## Known quirk: stray quote in PATH

The system PATH on this PC contains the entry `C:\Program Files (x86)\cloudflared"` with an unbalanced quote.
Programs such as Docker's credential helper lookup then miss every entry after it, and image downloads fail with
`docker-credential-desktop: executable file not found in %PATH%`. `buzz.py` removes the quote for the processes it
starts. The permanent fix is to delete that quote in Windows' environment variable settings.

## Rendering benchmark

Gazebo with the planned cameras: stereo 640 x 400 at 30 Hz plus ToF 224 x 172 at 15 Hz. Measured 2026-12-23
with `python buzz.py bench`, while another job kept the GPU 60-90% busy.

| Renderer | Speed vs real time | Stereo pairs per second | Frames lost |
|---|---|---|---|
| CPU (llvmpipe) | 1.5x | 46 | none |
| RTX 5060, no screen (EGL) | 2.3-3.1x | 70-94 | none |
| RTX 5060, virtual screen (GLX) | 3.0x | 89 | none |

The go/no-go gate was 20 stereo pairs per second at half real-time speed. Both CPU and GPU pass.
The GPU works through Mesa's `d3d12` driver and `/dev/dxg`. A `probe` mode shows what a new machine offers:
`python buzz.py bench probe`.

## Room for parallel flights

One simulated flight needs about 150 MB and 1.5 CPU cores without cameras, 230 MB and 2.5 cores with them.
CPU is the limit, not memory: about four flights at once are safe, so Docker's memory limit can stay as it is for now.

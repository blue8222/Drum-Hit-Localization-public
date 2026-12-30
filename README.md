# Drum Hit Localization

<p align="center">
  <img src="media/demo.gif" width="320" alt="Electronic snare being played while hit locations appear on the monitor">
</p>

*Striking the drum — the blue map shows each hit position (configurable zones). ([Watch the silent demo in HD](media/demo.mp4))*

An electronic snare drum that knows where it was struck with mm level accuracy. Piezoelectric sensors under a 14″ mesh head estimate the strike location in real time, so hits near the center, edge, or rim can trigger different sounds like a real acoustic snare.

## How it works

- **Time difference of arrival (TDOA):** waves propagation from a strike reaches each piezo at a slightly different time. Comparing those arrival times allows us to guess at a location, the same way GPS trilaterates from timing differences in satelites / radio towers.
- Four piezo sensors sit on a ring around the head, sampled in parallel by an STM32G473 (one ADC per channel, 100 kHz), with a center sensor as a fallback for edge hits.
- On-board analog front end per channel: clamping, 1.65 V biasing, op-amp buffering, and RC filtering before the ADCs.
- Strike position → **USB MIDI** note per zone to a computer/DAW, while a second USB CDC serial port streams telemetry and accepts live tuning commands.

## Repository layout

| Path | Contents |
| --- | --- |
| `boards/hit-localization-board/` | KiCad schematic/PCB design and Gerbers |
| `code/STM32CubeIDE/workspace_rev1.1/revision_2.0/` | Current STM32 firmware (`Core/Src/`: hit detection, TDOA solver, MIDI) and prebuilt binaries |
| `code/STM32CubeIDE/workspace_prototype/`, `workspace_rev1.0/` | Earlier prototype and Rev 1.0 firmware |
| `models/` | 3D-printable sensor mounts (STL/Fusion 360) |
| `notebooks/` | Team engineering notebooks — design decisions, testing, and build logs |
| `media/` | Demo GIF/MP4 used above |

## Quick start (host tools)

With the board connected over USB, the Python host tools visualize hits, monitor raw waveforms, and run grid calibration:

```powershell
pip install -r code/STM32CubeIDE/workspace_rev1.1/revision_2.0/host/requirements.txt
cd code/STM32CubeIDE/workspace_rev1.1/revision_2.0
.\run_view.bat         # live top-down map of strike locations (visual latency does not represent actual performance, python adds many ms)
.\run_monitor.bat      # raw sensor waveforms and channel monitor
.\run_calibration.bat  # guided grid calibration
```

The `.bat` scripts install missing Python dependencies automatically. Firmware is built in STM32CubeIDE from the `revision_2.0.ioc` project in the same folder.

## Team

ECE 445, Fall 2026 — Team 42: Tim Dager, Kadin Shaheen, and Oscar Li.

"""Tell teensy-cli the exact board (Teensy 4.1)."""
Import("env")
env.Replace(UPLOADERFLAGS=["--mcu=TEENSY41", "-w", "-s", "-v"])

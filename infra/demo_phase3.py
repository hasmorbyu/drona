"""Reuse the developer viewers and controlled shutdown for offline SITL."""
from demo_phase2 import main

if __name__ == '__main__':
    raise SystemExit(main(navigation=True))

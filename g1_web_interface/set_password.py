#!/usr/bin/env python3
"""
set_password.py — Interactive credential manager for G1 Web Interface
======================================================================
Run this to set or change the login username and password.

Usage:
    python3 set_password.py
    # or
    sudo systemctl restart g1-web   # reload after changing credentials
"""

import getpass
import json
import sys
from pathlib import Path

# Ensure we can import auth.py from the same directory
sys.path.insert(0, str(Path(__file__).parent))
from auth import hash_password, AUTH_CONFIG_FILE


def main():
    print("\n═══════════════════════════════════════════")
    print("  G1 Web Interface — Credential Manager")
    print("═══════════════════════════════════════════\n")

    # Show current username if set
    if AUTH_CONFIG_FILE.exists():
        try:
            cfg = json.loads(AUTH_CONFIG_FILE.read_text())
            current = cfg.get("username", "<not set>")
            print(f"  Current username: {current}")
        except Exception:
            pass
    else:
        print("  No credentials file found — creating new one.")

    print()

    # Get new username
    while True:
        username = input("  New username: ").strip()
        if len(username) < 3:
            print("  ✗ Username must be at least 3 characters.")
            continue
        if " " in username:
            print("  ✗ Username cannot contain spaces.")
            continue
        break

    # Get new password (hidden input, confirmed)
    while True:
        password = getpass.getpass("  New password: ")
        if len(password) < 8:
            print("  ✗ Password must be at least 8 characters.")
            continue
        confirm = getpass.getpass("  Confirm password: ")
        if password != confirm:
            print("  ✗ Passwords do not match. Try again.\n")
            continue
        break

    # Hash and save
    hashed = hash_password(password)
    config = {
        "username": username,
        "password_hash": hashed,
    }

    AUTH_CONFIG_FILE.write_text(
        json.dumps(config, indent=2), encoding="utf-8"
    )
    # Restrict permissions so only the owner can read it
    AUTH_CONFIG_FILE.chmod(0o600)

    print(f"\n  ✓ Credentials saved to: {AUTH_CONFIG_FILE}")
    print("  ✓ Restart the service to apply:  sudo systemctl restart g1-web\n")


if __name__ == "__main__":
    main()

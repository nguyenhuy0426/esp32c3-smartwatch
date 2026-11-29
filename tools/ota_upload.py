"""PlatformIO hook for uploads over WiFi (comm/wifi_ota.h on the watch).

  ota on                                               (watch console, USB or BLE)
  pio run -t upload --upload-port smartwatch.local     (laptop)

An IP address or *.local upload port makes PlatformIO use espota.py. This
script adds what espota needs:
  --auth       the OTA password, from the OTA_PASSWORD environment variable
               (the shell expands it, so it never appears in project files or
               in PlatformIO's verbose command echo; espota's --debug, which
               PlatformIO turns on and which prints every option, is dropped)
  --host_port  a fixed port the watch connects back to, so the firewall can
               let it in:  sudo ufw allow from <LAN>/24 to any port 3233 proto tcp
"""
import os
import sys

Import("env")  # noqa: F821 - provided by PlatformIO

HOST_PORT = "3233"


def _require_password(source, target, env):
    if not os.environ.get("OTA_PASSWORD"):
        sys.stderr.write(
            "OTA upload: set OTA_PASSWORD to the password stored on the watch "
            "(USB console: ota pass <password>), e.g. export OTA_PASSWORD=...\n")
        env.Exit(1)


if env.subst("$UPLOADER").endswith("espota.py"):  # noqa: F821
    flags = [f for f in env["UPLOADERFLAGS"] if f != "--debug"]  # noqa: F821
    env.Replace(UPLOADERFLAGS=flags + ["--host_port", HOST_PORT, '--auth="$$OTA_PASSWORD"'])  # noqa: F821
    env.AddPreAction("upload", _require_password)  # noqa: F821

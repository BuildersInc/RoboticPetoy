#!/usr/bin/env bash
# Erlaubt dem Devcontainer den Zugriff auf den X-Server des Hosts.
#
#   AUF DEM HOST ausführen (nicht im Container!):
#       ./x11-allow.sh          -> Zugriff erlauben
#       ./x11-allow.sh --revoke -> Zugriff wieder entziehen
#
#   Im Container aufgerufen, prüft es nur, ob X11 funktioniert.

set -euo pipefail

in_container() {
    [ -f /.dockerenv ] || [ -n "${REMOTE_CONTAINERS:-}" ] || [ -n "${CODESPACES:-}" ]
}

if in_container; then
    echo "Im Container erkannt (DISPLAY=${DISPLAY:-<leer>})."
    if [ -z "${DISPLAY:-}" ]; then
        echo "DISPLAY ist nicht gesetzt. Container mit gesetztem DISPLAY neu starten."
        exit 1
    fi
    if [ ! -S "/tmp/.X11-unix/X${DISPLAY#*:}" ] && [ ! -S "/tmp/.X11-unix/X${DISPLAY#:}" ]; then
        echo "X11-Socket für $DISPLAY fehlt in /tmp/.X11-unix. Ist der Mount aktiv?"
        exit 1
    fi
    # Testen, ob eine Verbindung möglich ist
    # xeyes läuft bei Erfolg bis zum Timeout (Exit 124), bei Ablehnung bricht es sofort ab.
    rc=0; timeout 2 xeyes >/dev/null 2>&1 || rc=$?
    if [ "$rc" -eq 124 ]; then
        echo "OK: X11-Verbindung funktioniert."
        exit 0
    fi
    echo "FEHLER: Der X-Server lehnt die Verbindung ab."
    echo "Führe dieses Script auf dem HOST aus (normales Terminal, nicht im VS-Code-Container):"
    echo "    bash <Pfad-zum-Projekt>/x11-allow.sh"
    exit 1
fi

# ---------- Host-Seite ----------
if ! command -v xhost >/dev/null 2>&1; then
    echo "xhost fehlt. Installieren mit:"
    echo "    Manjaro/Arch:  sudo pacman -S xorg-xhost"
    echo "    Ubuntu/Debian: sudo apt install x11-xserver-utils"
    exit 1
fi

if [ -z "${DISPLAY:-}" ]; then
    echo "DISPLAY ist nicht gesetzt. Bitte aus einer grafischen Sitzung ausführen."
    exit 1
fi

if [ "${1:-}" = "--revoke" ]; then
    xhost -local:
    echo "X11-Zugriff für lokale Verbindungen entzogen."
    exit 0
fi

# Lokale (nicht-netzwerk) Verbindungen erlauben – betrifft auch Docker-Container,
# die /tmp/.X11-unix eingebunden haben.
xhost +local:
echo "Fertig: Container auf diesem Rechner dürfen jetzt $DISPLAY verwenden."
echo "Test im Container: xeyes"

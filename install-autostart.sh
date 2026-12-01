#!/bin/sh
# Install a systemd service so Open Sky Site Watch starts on boot.
# Run from the source directory: sudo ./install-autostart.sh
set -eu

cd "$(dirname "$0")"
ROOT=$(pwd -P)

if [ "$(id -u)" -ne 0 ]; then
	exec sudo -- "$0" "$@"
fi

USER_NAME=${SUDO_USER:-}
if [ -z "$USER_NAME" ] || [ "$USER_NAME" = root ]; then
	echo "Run this from your normal account: sudo ./install-autostart.sh" >&2
	exit 1
fi

if [ ! -x "$ROOT/site-watch" ]; then
	echo "Build first: make" >&2
	exit 1
fi
if [ ! -f "$ROOT/site-watch.conf" ]; then
	echo "Missing $ROOT/site-watch.conf" >&2
	exit 1
fi
if pgrep -x site-watch >/dev/null 2>&1; then
	echo "site-watch is already running. Press Ctrl+C in its window, then run this again." >&2
	exit 1
fi

CONF=/etc/modprobe.d/rtl-sdr.conf
if [ ! -f "$CONF" ] || ! grep -Eq '^[[:space:]]*blacklist[[:space:]]+dvb_usb_rtl28xxu([[:space:]]|$)' "$CONF"; then
	if [ ! -f "$CONF" ]; then
		printf '%s\n' \
			'# Written by Open Sky Site Watch. Stops the kernel TV driver from taking the RTL-SDR.' \
			'blacklist dvb_usb_rtl28xxu' > "$CONF"
	else
		printf '\n%s\n' 'blacklist dvb_usb_rtl28xxu' >> "$CONF"
	fi
	echo "wrote $CONF"
else
	echo "blacklist already present"
fi

MODPROBE=$(command -v modprobe || true)
if [ -n "$MODPROBE" ]; then
	"$MODPROBE" -r dvb_usb_rtl28xxu 2>/dev/null || true
fi

GROUP_LINE=""
if getent group plugdev >/dev/null 2>&1; then
	usermod -a -G plugdev "$USER_NAME"
	GROUP_LINE="Group=plugdev"
fi

PRE_LINE=""
if [ -n "$MODPROBE" ]; then
	PRE_LINE="ExecStartPre=-+$MODPROBE -r dvb_usb_rtl28xxu"
fi

cat > /etc/systemd/system/site-watch.service << EOF
[Unit]
Description=Open Sky Site Watch
After=network.target

[Service]
Type=simple
User=$USER_NAME
$GROUP_LINE
WorkingDirectory=$ROOT
$PRE_LINE
ExecStart=$ROOT/site-watch $ROOT/site-watch.conf
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable --now site-watch.service
echo "site-watch will start on boot as $USER_NAME"
systemctl --no-pager --full status site-watch.service || true
echo "Log: sudo journalctl -u site-watch -f"

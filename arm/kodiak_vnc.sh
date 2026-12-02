#!/bin/sh
# kodiak_vnc.sh -- the X/VNC server kodiak_arm --display draws on (after henry's
# ultra96v2_driver/newport_vnc.sh, which owns :2; IRIX's desktop is :1).
#
#   kodiak_arm (CG14/TCX model) --Xlib, unix socket--> Xtightvnc :3 <--VNC 5903-- viewer
#
# X is local only (-nolisten tcp + a per-run MIT-MAGIC-COOKIE); VNC uses the
# board's VNC password file (make one with vncpasswd).  Run as root on the board.
#
# Usage:  ./kodiak_vnc.sh start | stop | status
#   then: DISPLAY=:3 XAUTHORITY=/home/root/.kodiakvnc.auth kodiak_arm ... --cg14 --display :3
set -u
DISP=3
VNCPORT=$((5900 + DISP))
GEOM=1280x1024                      # the largest CG14 mode; NeXTSTEP uses 1152x900
DEPTH=24                            # x_display.cc needs a 24-bit RGB888 visual
AUTHF=/home/root/.kodiakvnc.auth
PIDF=/var/run/kodiakvnc.pid
LOGF=/var/log/kodiakvnc.log
PASSF=/home/root/.vnc/passwd

log() { echo "[kodiak_vnc] $*"; }

running() {
	[ -f "$PIDF" ] && kill -0 "$(cat $PIDF)" 2>/dev/null \
		&& [ "$(readlink /proc/$(cat $PIDF)/exe)" = "$(command -v Xtightvnc)" ]
}

start() {
	if running; then
		log "already running (pid $(cat $PIDF))"
		return 0
	fi
	[ -f "$PASSF" ] || { log "FATAL: no VNC password file $PASSF (run vncpasswd)"; return 1; }
	cookie=$(od -An -N16 -tx1 /dev/urandom | tr -d ' \n')
	rm -f "$AUTHF"; touch "$AUTHF"; chmod 600 "$AUTHF"
	xauth -f "$AUTHF" add ":$DISP" MIT-MAGIC-COOKIE-1 "$cookie"
	log "starting Xtightvnc :$DISP ($GEOM x$DEPTH), VNC on 0.0.0.0:$VNCPORT"
	Xtightvnc ":$DISP" -desktop "Kodiak" -geometry "$GEOM" -depth "$DEPTH" \
		-nolisten tcp -auth "$AUTHF" -rfbauth "$PASSF" -rfbport "$VNCPORT" -alwaysshared \
		> "$LOGF" 2>&1 &
	echo $! > "$PIDF"
	i=0
	while [ $i -lt 20 ]; do
		DISPLAY=":$DISP" XAUTHORITY="$AUTHF" xdpyinfo > /dev/null 2>&1 && break
		sleep 0.5; i=$((i + 1))
	done
	if ! DISPLAY=":$DISP" XAUTHORITY="$AUTHF" xdpyinfo > /dev/null 2>&1; then
		log "FATAL: X server not answering"
		tail -5 "$LOGF"
		return 1
	fi
	log "up (pid $(cat $PIDF)); run kodiak_arm with DISPLAY=:$DISP XAUTHORITY=$AUTHF --display :$DISP"
}

stop() {
	if running; then
		p=$(cat "$PIDF")
		kill "$p"
		log "stopped Xtightvnc pid $p"
	else
		log "not running"
	fi
	rm -f "$PIDF"
}

status() {
	if running; then
		log "running pid $(cat $PIDF); VNC fpga.local:$VNCPORT, display :$DISP"
	else
		log "not running"
	fi
}

case "${1:-}" in
	start) start ;;
	stop) stop ;;
	status) status ;;
	*) echo "usage: $0 start|stop|status"; exit 1 ;;
esac

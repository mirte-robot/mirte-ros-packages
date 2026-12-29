#!/bin/bash
# set -x
# The default text on the OLED. It is shown by ROS (default_screen_script), and
# by the OLED status daemon while ROS does not use the MCU (tmx_oled_tool -s).
#
# Everything this script prints is shown on the OLED: 7 lines of at most 21
# characters (a longer line continues on the next line). It runs every few
# seconds, the first argument counts up on every run, so lines can switch
# between items (e.g. multiple IP addresses).
#
# The bottom of the OLED is the easiest to read, so the most important
# information for finding problems is at the bottom (top to bottom):
#   time and uptime (switching), and battery
#   users: of the web interface (computers) and SSH (connections), per IP
#   CPU / memory / temperature
#   name of the robot
#   WiFi network and signal strength (or <AP-mode>)
#   IP addresses, with the interface
#   ROS state
#
# "last-words": what the OLED shows when the robot shuts down or reboots. ROS
# or the daemon runs this at the start of the shutdown (mirte_shutdown.sh), and
# when it stops. The lines before "@final" are shown right away, the lines
# after it when the computer is completely down. A line "@logo" shows the MIRTE
# logo, with the other lines as text below it (3 lines); only "@logo" shows
# "Booting... (xs)" below the logo. Print nothing to keep the screen as it is.
# The reason for the shutdown (e.g. "Battery low") is in the file below,
# written by mirte_poweroff; no file: the user shut the robot down.
SHUTDOWN_REASON_FILE=/run/mirte/shutdown_reason

# if /home/mirte/.mirte_settings.sh exist, source it
if [ -f /home/mirte/.mirte_settings.sh ]; then
	source /home/mirte/.mirte_settings.sh
fi

if [ "$1" = "last-words" ]; then
	jobs=$(systemctl list-jobs --no-legend 2>/dev/null)
	# Without systemd (e.g. the hard reboot of wifi-watchdog.sh): the kind that
	# was written in /run/mirte/shutting_down
	if ! echo "$jobs" | grep -qE "(reboot|poweroff|halt).target"; then
		jobs="$(cat /run/mirte/shutting_down 2>/dev/null).target"
	fi
	reason=$(head -c 42 "$SHUTDOWN_REASON_FILE" 2>/dev/null) # 2 lines at most
	if echo "$jobs" | grep -q "reboot.target"; then
		echo "@logo"
		echo "Rebooting..."
		[ -n "$reason" ] && echo "$reason"
		# When the computer is down: the logo with "Booting... (xs)"
		echo "@final"
		echo "@logo"
	elif echo "$jobs" | grep -qE "poweroff.target|halt.target"; then
		echo "@logo"
		echo "Shutting down..."
		[ -n "$reason" ] && echo "$reason"
		echo "@final"
		echo "@logo"
		if [[ $MIRTE_TYPE == "mirte-master" || $MIRTE_TYPE == "mirte_master" ]]; then
			# The power board switches the robot off by itself
			echo "Shutting down..."
		else
			echo "You can switch off"
			echo "the robot now"
		fi
		# keep the reason visible (the first line of it)
		[ -n "$reason" ] && echo "${reason:0:21}"
	fi
	# Otherwise only ROS or the daemon was stopped: show nothing new.
	exit
fi

# Your own message on the whole screen, e.g. from a button script (see
# mirte_oled_message in mirte-install-scripts): shown instead of the status
# below, until it is removed.
OLED_MESSAGE_FILE=/run/mirte/oled_message
if [ -s "$OLED_MESSAGE_FILE" ]; then
	head -n 7 "$OLED_MESSAGE_FILE"
	exit
fi

counter=${1:-0}
LINE_WIDTH=21

# Print left and right on one line, right aligned. Fails if it does not fit.
left_right() {
	local left=$1 right=$2
	if [ -z "$right" ]; then
		echo "$left"
		return
	fi
	local space=$((LINE_WIDTH - ${#left} - ${#right}))
	if [ "$space" -lt 1 ]; then
		return 1
	fi
	printf '%s%*s%s\n' "$left" "$space" "" "$right"
}

# Print "label value" with a tag at the right, shortened only when needed:
#   "IP: 192.168.0.24  wlan" -> "IP:145.94.123.45 wlan" -> "IP:192.168.100.100 w"
labeled_line() {
	local label=$1 value=$2 tag=$3 short_tag=$4
	left_right "$label $value" "$tag" ||
		left_right "$label$value" "$tag" ||
		left_right "$label$value" "$short_tag" || {
		local line="$label$value $short_tag"
		echo "${line:0:LINE_WIDTH}"
	}
}

# Print the first of the arguments that fits on a line, or else the last one
# cut off.
fit_line() {
	local line
	for line in "$@"; do
		if [ ${#line} -le $LINE_WIDTH ]; then
			echo "$line"
			return
		fi
	done
	echo "${line:0:LINE_WIDTH}"
}

# Pick one item from the arguments, a different one on every run
pick() {
	local items=("$@")
	echo "${items[$((counter % ${#items[@]}))]}"
}

# --- Time and uptime (switching), and battery
read -r up_seconds _ </proc/uptime
up_seconds=${up_seconds%.*}
days=$((up_seconds / 86400))
hours=$((up_seconds % 86400 / 3600))
minutes=$((up_seconds % 3600 / 60))
if [ "$days" -gt 0 ]; then
	uptime_text="Up ${days}d ${hours}h"
elif [ "$hours" -gt 0 ]; then
	uptime_text="Up ${hours}h${minutes}m"
else
	uptime_text="Up ${minutes}m"
fi
# The time only when it is synchronised, otherwise it can be wrong
if [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = "yes" ]; then
	time_text=$(pick "$(date +"%H:%M:%S")" "$uptime_text")
else
	time_text=$uptime_text
fi
# The battery is in /run/mirte/power, written by the power watcher (in ROS, or
# in the OLED status daemon), only on robots with a battery (e.g. the MIRTE
# Master). Old data (no measurement for 5 minutes): something is wrong, e.g.
# wrong pins in the config.
battery_text=""
capacity=$(sed -n 's/^POWER_SUPPLY_CAPACITY=//p' /run/mirte/power 2>/dev/null)
updated=$(sed -n 's/^MIRTE_UPDATED=//p' /run/mirte/power 2>/dev/null)
if [ -n "$capacity" ] && [ "${updated%.*}" -ge $((up_seconds - 300)) ]; then
	battery_text="Bat ${capacity}%"
elif [ -f /run/mirte/power ] && [ "$up_seconds" -gt 300 ]; then
	battery_text="Bat: no data!"
fi
left_right "$time_text" "$battery_text"

# --- Users of the web interface and SSH, per IP
# The web interface goes through nginx (port 80), also its connection to ROS:
# rosbridge (9090) itself only sees nginx, on the robot. Other programs can
# still connect to rosbridge directly. A browser opens several connections, so
# for the web every IP counts once.
web_port=80
rosbridge_port=9090
ssh_port=22
connections=$(ss -Htn state established "( sport = :$web_port or sport = :$rosbridge_port or sport = :$ssh_port )" 2>/dev/null |
	awk -v web=$web_port -v rosbridge=$rosbridge_port '{
		n = split($(NF-1), local_parts, ":"); port = local_parts[n]
		peer = $NF; sub(/:[0-9]+$/, "", peer); gsub(/[\[\]]/, "", peer); sub(/^::ffff:/, "", peer)
		if (peer ~ /^127\./ || peer == "::1") next   # programs on the robot itself
		if (port == rosbridge) port = web
		if (port == web && seen[peer]++) next
		print peer, port
	}')
web_count=$(echo "$connections" | awk -v p=$web_port '$2 == p' | wc -l)
ssh_count=$(echo "$connections" | awk -v p=$ssh_port '$2 == p' | wc -l)
if [ -z "$connections" ]; then
	echo "Users: none"
else
	users=("Users: $web_count web, $ssh_count ssh")
	# Then each user: "web: 192.168.0.10 (2)", the number only if more than one
	# connection comes from that IP.
	for kind in web ssh; do
		port=$web_port
		[ "$kind" = ssh ] && port=$ssh_port
		while read -r count peer; do
			[ -n "$peer" ] || continue
			number=""
			[ "$count" -gt 1 ] && number="($count)"
			users+=("$(fit_line "$kind: $peer${number:+ $number}" "$kind:$peer${number:+ $number}" "$kind:$peer$number" "$kind:$peer")")
		done < <(echo "$connections" | awk -v p="$port" '$2 == p {print $1}' | sort | uniq -c)
	done
	pick "${users[@]}"
fi

# --- CPU / memory / temperature, one at a time
case $((counter % 3)) in
0)
	# CPU usage over half a second, from the time counters in /proc/stat
	read -r _ user nice system idle iowait irq softirq steal _ </proc/stat
	busy1=$((user + nice + system + irq + softirq + steal))
	total1=$((busy1 + idle + iowait))
	sleep 0.5
	read -r _ user nice system idle iowait irq softirq steal _ </proc/stat
	busy2=$((user + nice + system + irq + softirq + steal))
	total2=$((busy2 + idle + iowait))
	echo "CPU: $(((busy2 - busy1) * 100 / (total2 - total1 > 0 ? total2 - total1 : 1)))%"
	;;
1)
	# Memory in use: everything that is not available for new programs
	awk '/^MemTotal:/ {total = $2} /^MemAvailable:/ {available = $2}
		END {printf "Mem: %d%%\n", (total - available) * 100 / total}' /proc/meminfo
	;;
2)
	# Temperature of the CPU (or else the first sensor), in millidegrees
	zone=$(grep -l -i cpu /sys/class/thermal/thermal_zone*/type 2>/dev/null | head -1)
	zone=${zone:-/sys/class/thermal/thermal_zone0/type}
	millidegrees=$(cat "$(dirname "$zone")/temp" 2>/dev/null)
	echo "Temp: ${millidegrees:+$((millidegrees / 1000))C}"
	;;
esac

# --- Name of the robot
echo "Name: $(cat /etc/hostname)"

# --- WiFi: network and signal strength, or <AP-mode>
wifi_dev=$(basename "$(dirname "$(ls -d /sys/class/net/*/wireless 2>/dev/null | head -1)")")
wifi_type=$(iw dev "$wifi_dev" info 2>/dev/null | awk '$1 == "type" {print $2}')
ssid=$(iwgetid -r "$wifi_dev" 2>/dev/null)
if [ "$wifi_type" = "AP" ]; then
	echo "WiFi: <AP-mode>"
elif [ -z "$ssid" ]; then
	# NetworkManager's own state: "connecting" only while it really tries a
	# network (e.g. a known one at boot, before network_setup.sh starts the
	# access point). Its states while trying are all "connecting (...)".
	case $(nmcli -g GENERAL.STATE device show "$wifi_dev" 2>/dev/null) in
	*connecting*) echo "WiFi: connecting..." ;;
	*) echo "WiFi: not connected" ;;
	esac
else
	# Signal in dBm, shown as 0-4 bars like on a phone
	dbm=$(awk -v d="$wifi_dev:" '$1 == d {print int($4)}' /proc/net/wireless)
	bars=0
	for limit in -85 -75 -67 -55; do
		[ "${dbm:--100}" -ge "$limit" ] && bars=$((bars + 1))
	done
	signal="[$(printf '%*s' "$bars" "" | tr ' ' '#')$(printf '%*s' $((4 - bars)) "" | tr ' ' '.')]"
	# Only cut the network name when it does not fit
	room=$((LINE_WIDTH - ${#signal} - 7))
	left_right "WiFi: ${ssid:0:room}" "$signal"
fi

# --- IP addresses of the connected interfaces, one at a time
interface_tag() {
	case $1 in
	"$wifi_dev") [ "$wifi_type" = "AP" ] && echo "ap" || echo "wlan" ;;
	eth* | en*) echo "eth" ;;
	usb*) echo "usb" ;;
	*) echo "${1:0:4}" ;;
	esac
}
ip_lines=()
while read -r _ dev _ address _; do
	case $dev in docker* | br-* | veth*) continue ;; esac
	# only interfaces with a cable or connection
	[ "$(cat /sys/class/net/"$dev"/carrier 2>/dev/null)" = "1" ] || continue
	tag=$(interface_tag "$dev")
	ip_lines+=("$(labeled_line "IP:" "${address%/*}" "$tag" "${tag:0:1}")")
done < <(ip -4 -o addr show scope global)
if [ ${#ip_lines[@]} -eq 0 ]; then
	echo "IP: none"
else
	pick "${ip_lines[@]}"
fi

# ROS state:
# - running: the ROS telemetrix node holds the MCU (its serial port lock)
# - starting: ROS runs, but does not have the MCU (yet)
# - restarting: ROS stopped, and systemd will start it again
# - waiting to start: systemd will start ROS (at boot)
# This also works when ROS was started by hand (ros2 launch).
service=mirte-ros
if systemctl -q is-enabled mirte-master-ros 2>/dev/null; then
	service=mirte-master-ros
fi
ros_holds_mcu() {
	# The node has a serial port (/dev/tty*) open and holds its lock
	for pid in $(pgrep -f mirte_telemetrix_cpp_node); do
		for fd in /proc/"$pid"/fd/*; do
			dev=$(readlink "$fd")
			if [[ "$dev" == /dev/tty* ]]; then
				inode=$(stat -L -c %i "$dev")
				grep -q " $pid [0-9a-f]*:[0-9a-f]*:$inode " /proc/locks && return 0
			fi
		done
	done
	return 1
}
ros_state="stopped"
if ros_holds_mcu; then
	# Who can reach ROS: only this computer, or the ROS domain on the network
	if [ "$ROS_LOCALHOST_ONLY" = "1" ]; then
		ros_state="running (local)"
	else
		# Without ROS_DOMAIN_ID, ROS uses domain 0
		ros_state="running (ID ${ROS_DOMAIN_ID:-0})"
	fi
else
	if pgrep -f mirte_telemetrix_cpp_node >/dev/null ||
		[ "$(systemctl show "$service" -p ActiveState --value)" = "active" ]; then
		ros_state="starting"
	elif [ "$(systemctl show "$service" -p SubState --value)" = "auto-restart" ]; then
		ros_state="restarting ($(systemctl show "$service" -p NRestarts --value))"
	elif [ -n "$(systemctl list-jobs "$service.service" --no-legend 2>/dev/null)" ]; then
		# At boot: systemd will start ROS, but it waits for its turn (e.g. for
		# the network)
		ros_state="waiting to start"
	fi
fi
echo "ROS: $ros_state"

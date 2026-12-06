#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Puts an EtherCAT interface's interrupts on the real-time CPU (the one isolated for mount-rt)
# and raises their PREEMPT_RT interrupt threads above mount-rt's loop, so frames from the
# drives are handled where mount-rt waits for them and nothing else (camera traffic over USB or
# GigE, Python services) can delay them. Without this a GigE capture lost EtherCAT frames.
#
#   ethercat-irq IFACE [CPU] [PRIORITY]      defaults: eth0 3 90 (mount-rt's loop runs at 80)
#
# Installed by deploy/pi/ethercat-irq@.service (see deploy/README.md); safe to run again.
set -eu
IFACE=${1:-eth0}
CPU=${2:-3}
PRIO=${3:-90}

# The interface's interrupts (the onboard Pi 4 port has two) appear once the link is up.
i=0
while :; do
    IRQS=$(awk -v n="$IFACE" '$NF == n { sub(":", "", $1); print $1 }' /proc/interrupts)
    [ -n "$IRQS" ] && break
    i=$((i + 1))
    [ "$i" -ge 30 ] && { echo "ethercat-irq: no interrupts for $IFACE" >&2; exit 1; }
    sleep 1
done
for irq in $IRQS; do
    echo "$CPU" > "/proc/irq/$irq/smp_affinity_list"
    pid=$(pgrep -x "irq/$irq-$IFACE" || true)
    if [ -n "$pid" ]; then
        chrt -f -p "$PRIO" "$pid"
    fi
    echo "ethercat-irq: $IFACE irq $irq -> CPU $(cat "/proc/irq/$irq/effective_affinity_list"), thread ${pid:-none} FIFO $PRIO"
done

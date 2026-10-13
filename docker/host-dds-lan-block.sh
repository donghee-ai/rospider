#!/usr/bin/env bash
# 컨테이너(network_mode: host)의 DDS·Gazebo 멀티캐스트가 집 LAN으로 나가 인터넷이
# 끊기던 문제 (2026-10-13). 컨테이너는 손대지 않고 호스트 NIC의 이그레스(tc)에서
# 239.255.0.0/16 (DDS SPDP 239.255.0.1, gz-transport 239.255.0.7)만 떨어뜨린다.
#
# 왜 ufw/iptables가 아니라 tc인가: netfilter OUTPUT에서 막으면 커널이 같은 PC의
# 노드들에게 돌려주는 멀티캐스트 루프백 사본까지 같이 버려져 로컬 디스커버리가 깨진다.
# tc 이그레스는 실제로 선을 타는 패킷만 보므로 로컬 사본(lo)은 그대로다.
# 멀티캐스트가 안 나가면 LAN 피어를 못 찾으니 유니캐스트도 나가지 않는다.
#
#   sudo docker/host-dds-lan-block.sh apply    # 지금 켜기
#   sudo docker/host-dds-lan-block.sh remove   # 끄기 (실기체를 LAN으로 붙일 때)
#        docker/host-dds-lan-block.sh status   # 규칙과 떨어뜨린 패킷 수
# 재부팅 후에도 유지하려면 host-dds-lan-block.service 참고.
set -euo pipefail

IFACE="${IFACE:-$(ip -4 route show default | awk '{print $5; exit}')}"
MCAST=239.255.0.0/16
PRIO=10

case "${1:-status}" in
	apply)
		tc qdisc add dev "$IFACE" clsact 2>/dev/null || true
		# 같은 키의 flower 필터가 이미 있으면 add가 "File exists"로 실패한다 —
		# 두 번 실행(수동 apply 뒤 systemd)해도 되게 먼저 지운다
		tc filter del dev "$IFACE" egress prio "$PRIO" 2>/dev/null || true
		tc filter add dev "$IFACE" egress prio "$PRIO" protocol ip \
			flower dst_ip "$MCAST" action drop
		echo "blocked egress $MCAST on $IFACE"
		;;
	remove)
		tc filter del dev "$IFACE" egress prio "$PRIO" 2>/dev/null || true
		echo "unblocked $MCAST on $IFACE"
		;;
	status)
		echo "iface: $IFACE"
		tc -s filter show dev "$IFACE" egress
		;;
	*)
		echo "usage: $0 apply|remove|status" >&2
		exit 2
		;;
esac

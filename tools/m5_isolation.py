"""Shared guard for M5 comparison and locked-observation workers."""
import os
import socket

from check_m0 import check


def isolated():
    for kind in ('net', 'ipc'):
        host = os.environ.get('HOST_' + kind.upper())
        check(host and host != os.readlink('/proc/self/ns/' + kind), 'private namespace required')
    check(socket.if_nameindex() == [(1, 'lo')] and os.getenv('ROS_DOMAIN_ID') == '96'
          and os.getenv('ROS_LOCALHOST_ONLY') == '1', 'use bash tools/check_m5.bash')

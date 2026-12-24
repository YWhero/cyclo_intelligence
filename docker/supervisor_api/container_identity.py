"""Identify Docker containers even with a custom hostname/private cgroup namespace."""
from pathlib import Path
import re


def docker_container_id(mountinfo_path='/proc/self/mountinfo'):
    try:
        lines = Path(mountinfo_path).read_text().splitlines()
    except OSError:
        return None
    for line in lines:
        fields = line.split()
        if len(fields) < 5 or fields[4] not in (
            '/etc/hostname', '/etc/hosts', '/etc/resolv.conf'
        ):
            continue
        match = re.search(r'/containers/([0-9a-f]{64})/(?:hostname|hosts|resolv\.conf)$', fields[3])
        if match:
            return match.group(1)
    return None

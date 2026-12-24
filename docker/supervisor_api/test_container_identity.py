import tempfile
import unittest
from pathlib import Path
from container_identity import docker_container_id


class IdentityTests(unittest.TestCase):
    def test_custom_docker_root_and_each_identity_mount(self):
        expected = 'e' * 64
        for name in ('hostname', 'hosts', 'resolv.conf'):
            with self.subTest(name=name), tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / 'mountinfo'
                path.write_text(f'3011 3000 259:0 /docker/containers/{expected}/{name} /etc/{name} rw - ext4 /dev/nvme0n1 rw\n')
                self.assertEqual(docker_container_id(path), expected)

    def test_unrelated_mounts_do_not_identify_container(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'mountinfo'
            path.write_text(f'1 2 3 /docker/containers/{"e" * 64}/hostname /data rw - ext4 /dev/a rw\n')
            self.assertIsNone(docker_container_id(path))

    def test_unavailable_mountinfo(self):
        self.assertIsNone(docker_container_id('/does-not-exist/mountinfo'))


if __name__ == '__main__':
    unittest.main()

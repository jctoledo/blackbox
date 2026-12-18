"""Exercise release policy against a throwaway Git remote."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class ReleaseSource(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.git("init", "--bare", "origin.git")
        self.git("init", "-b", "main", "checkout")
        self.root /= "checkout"
        self.git("config", "user.name", "Test")
        self.git("config", "user.email", "test@example.org")
        self.git("config", "commit.gpgsign", "false")
        self.git("config", "tag.gpgsign", "false")
        self.git("remote", "add", "origin", "../origin.git")
        (self.root / "scripts").mkdir()
        shutil.copy(Path(__file__).resolve().parents[1] / "scripts/release.sh",
                    self.root / "scripts")
        self.git("add", "scripts")
        self.git("commit", "-m", "main")
        self.git("push", "origin", "main")

    def git(self, *args):
        return subprocess.check_output(
            ["git", *args], cwd=self.root, text=True, stderr=subprocess.PIPE
        ).strip()

    def release(self, version, *args, ok=True):
        result = subprocess.run(
            ["bash", "scripts/release.sh", version, *args], cwd=self.root,
            env=dict(os.environ, GITHUB_REF="refs/tags/" + version,
                     GITHUB_SHA=self.git("rev-parse", "HEAD")),
            capture_output=True, text=True,
        )
        self.assertEqual(result.returncode == 0, ok, result.stderr)

    def test_publish_only_requested_tag_and_never_replace(self):
        tag = "v1.0.0-beta.1"
        self.git("tag", "-a", "other", "-m", "other")
        self.git("config", "push.followTags", "true")
        self.release(tag)
        self.assertEqual(self.git("tag"), "other")
        self.release(tag, "--push")
        published = self.git("ls-remote", "--refs", "--tags", "origin")
        self.assertEqual(published, self.git("rev-parse", tag) + "\trefs/tags/" + tag)
        self.git("switch", "--detach", tag)
        self.release(tag, "--verify")
        self.git("switch", "main")
        self.git("tag", "-d", tag)
        self.release(tag, "--push", ok=False)
        self.assertEqual(self.git("ls-remote", "--refs", "--tags", "origin"), published)

    def test_reject_branch_and_unpublished_main_even_if_tagged(self):
        tag = "v1.0.0"
        self.git("switch", "-c", "topic")
        self.release(tag, "--push", ok=False)
        self.git("switch", "main")
        self.git("commit", "--allow-empty", "-m", "unpublished")
        self.release(tag, "--push", ok=False)
        self.git("tag", tag)
        self.release(tag, "--verify", ok=False)
        self.assertFalse(self.git("ls-remote", "--tags", "origin"))

import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from PySide6.QtWidgets import QApplication, QFileDialog

from autocalib.gui import Window, desktop_environment


class OutputFolderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.window = Window()
        self.addCleanup(self.window.close)
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.parent = Path(temporary.name)
        self.target = self.parent / "中文 AutoCalib" / "结果"
        self.window.folder.setText(str(self.target))

    def test_picker_starts_at_existing_parent(self):
        with patch.object(QFileDialog, "getExistingDirectory", return_value=str(self.parent)) as select:
            self.window.browse.click()
            _, _, directory, flags = select.call_args.args
            self.assertEqual(Path(directory).resolve(), self.parent.resolve())
            self.assertTrue(flags & QFileDialog.Option.DontUseNativeDialog)
        self.assertEqual(Path(self.window.folder.text()), self.parent)

    def test_open_creates_new_output_folder(self):
        with patch.object(self.window, "launch_file_manager") as launch:
            self.window.open_dir.click()
            launch.assert_called_once_with(self.target)
        self.assertTrue(self.target.is_dir())

    def test_open_rejects_a_file_as_folder(self):
        self.target.parent.mkdir()
        self.target.touch()
        with patch.object(self.window, "launch_file_manager") as launch:
            self.window.open_dir.click()
            launch.assert_not_called()
        self.assertIn("无法打开输出目录", self.window.message.text())

    def test_file_manager_failure_is_visible(self):
        proc = Mock()
        proc.poll.return_value = 3
        self.window.folder_opener = proc, self.target
        self.window.poll_output_folder()
        self.assertIsNone(self.window.folder_opener)
        self.assertIn("退出码 3", self.window.message.text())

    def test_external_manager_gets_original_library_path(self):
        with patch("sys.frozen", True, create=True), patch("sys._MEIPASS", "/bundle", create=True):
            with patch.dict(os.environ, LD_LIBRARY_PATH="/bundle", LD_LIBRARY_PATH_ORIG="/normal",
                            QT_PLUGIN_PATH="/bundle/Qt/plugins"):
                env = desktop_environment()
        self.assertEqual(env["LD_LIBRARY_PATH"], "/normal")
        self.assertNotIn("QT_PLUGIN_PATH", env)


if __name__ == "__main__":
    unittest.main()

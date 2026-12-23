"""No hardware, no ROS graph, no subprocess execution."""
from argparse import Namespace
from contextlib import redirect_stderr
import io
import os
from pathlib import Path
import unittest
from unittest.mock import patch

import start_m5 as app


class FieldModes(unittest.TestCase):
    def test_invalid_modes_never_start(self):
        with patch.object(app, 'dispatch') as dispatch, redirect_stderr(io.StringIO()):
            for args in (['--man'], ['--live', '--manual'], ['--manual', '--review', 'record.json']):
                with self.assertRaises(SystemExit):
                    app.main(args)
            dispatch.assert_not_called()

    def test_remote_refused_before_launch(self):
        with patch.dict(os.environ, SSH_CONNECTION='remote'), patch.object(app, 'checked_scene') as scene:
            with self.assertRaises(RuntimeError):
                app.desktop()
            scene.assert_not_called()

    def test_default_requires_desktop_and_explicit_field_handover(self):
        with patch.object(app, 'desktop', side_effect=RuntimeError('remote')), \
                patch.object(app, 'checked_scene') as scene, redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                app.main([])
            scene.assert_not_called()
        with patch.object(app, 'desktop') as local, patch.object(app, 'checked_scene', return_value=Path('/scene')), \
                patch.object(app.subprocess, 'run'), patch.object(app.subprocess, 'check_output', return_value='active'), \
                patch.object(app.os, 'execvp') as launch:
            app.main([])
            local.assert_called_once()
            self.assertEqual(launch.call_args.args[1][1:], ['--manual', '--scene', str(Path('/scene'))])

    def test_live_cannot_request_handover(self):
        scene = Path('/test/scene.yaml')
        with patch.object(app, 'desktop'), patch.object(app, 'checked_scene', return_value=scene), \
                patch.object(app.subprocess, 'run') as run, \
                patch.object(app.subprocess, 'check_output', return_value='active') as state:
            args = Namespace(review=None, check=False, live=True, manual=False)
            self.assertEqual(app.dispatch(args)[1:], ['--preview', '--scene', str(scene)])
            args.live, args.manual = False, True
            self.assertEqual(app.dispatch(args)[1:], ['--manual', '--scene', str(scene)])
            state.return_value = 'inactive'
            with self.assertRaisesRegex(RuntimeError, '未运行'):
                app.dispatch(args)
            self.assertTrue(all(c.args[0][1] == '--check' for c in run.call_args_list))

    def test_review_never_calls_field_mode(self):
        with patch.object(app, 'desktop') as desktop, patch.object(app.subprocess, 'run') as run:
            run.return_value.stdout = 'M5 SNAPSHOT REVIEW /case/snapshot.mtc.json\n'
            run.return_value.returncode = 0
            command = app.dispatch(Namespace(review=Path(__file__)))
            self.assertEqual(command[-2:], ['--preview', '/case/snapshot.mtc.json'])
            self.assertIn('--snapshot', run.call_args.args[0])
            desktop.assert_not_called()


if __name__ == '__main__':
    unittest.main()

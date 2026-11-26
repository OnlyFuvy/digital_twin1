"""Проверки Tk-пульта на сохранённом штатном журнале. Для запуска нужен дисплей."""
import unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np


class WorkbenchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import tkinter as tk
            cls.root = tk.Tk()
        except (ImportError, RuntimeError) as error:
            raise unittest.SkipTest(str(error))
        except tk.TclError as error:
            raise unittest.SkipTest(str(error))
        from dtwin.desktop import Workbench
        reference = Path(__file__).resolve().parents[1] / 'results' / 'reference'
        cls.app = Workbench(cls.root, reference)
        cls.root.update()

    @classmethod
    def tearDownClass(cls):
        cls.app.close()

    def test_one_row_per_tick_and_minute_jumps(self):
        app = self.app
        app.book.select(3)
        self.root.update()
        with patch.object(self.root, 'after', return_value='timer'), patch.object(self.root, 'after_cancel'):
            app.seek(0)
            app.toggle()
            app.tick()
            self.assertEqual(app.time[app.i], .1)
            app.pause()
            app.tick()
            self.assertEqual(app.time[app.i], .1)
            for seconds, expected in ((60,60.1),(-60,.1),(-60,0)):
                app.jump_seconds(seconds)
                self.assertEqual(app.time[app.i], expected)
                self.assertEqual(app.table.selection(), (str(app.i),))
            app.seek(len(app.time)-2)
            app.toggle()
            app.tick()
            self.assertFalse(app.playing)
            app.jump_seconds(60)
            self.assertEqual(app.i, len(app.time)-1)
            app.toggle()
            self.assertEqual(app.i, 0)
            app.pause()

    def test_every_curve_uses_selected_journal_row(self):
        app = self.app
        app.book.select(2)
        self.root.update()
        app.seek(3000)
        for group in ['Обзор', *app.groups]:
            with self.subTest(group=group):
                app.chart_group.set(group)
                app.draw_charts()
                self.assertTrue(app.points)
                for column, point in app.points:
                    np.testing.assert_allclose(point.get_xdata(), [300.0])
                    np.testing.assert_allclose(point.get_ydata(), [app.data[3000,column]],equal_nan=True)
                if group=='US_DOWN':
                    self.assertIn('нет данных',app.chart_readout.cget('text'))

# test_sim_ui.py -- headless smoke tests of the pygame UI.
#   python test_sim_ui.py        (sets SDL_VIDEODRIVER=dummy itself)

import os
import tempfile
import unittest

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

import pygame

import sim_ui                    # (also makes grid_nav importable from ../)
import grid_nav


def key(app, k):
    app.on_event(pygame.event.Event(pygame.KEYDOWN, key=k))


def click(app, pos, button=1):
    app.on_event(pygame.event.Event(pygame.MOUSEBUTTONDOWN, pos=pos, button=button))
    app.on_event(pygame.event.Event(pygame.MOUSEBUTTONUP, pos=pos, button=button))


class TestUI(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()

    def setUp(self):
        grid_nav.ROWS, grid_nav.COLS = 3, 3
        self.app = sim_ui.App(headless=True)

    def test_both_modes_draw_every_frame(self):
        for mode in ("twin", "grid"):
            self.app.set_mode(mode)
            self.assertEqual(self.app.rec.mode, mode)
            for i in range(0, len(self.app.rec.frames), 7):
                self.app.playhead = i
                self.app.frame(0.0)
            self.assertEqual(self.app.rec.outcome, "ARRIVED")

    def test_play_pause_step_speed(self):
        a = self.app
        key(a, pygame.K_SPACE)
        self.assertTrue(a.playing)
        a.frame(0.5)
        self.assertEqual(a.frame_i, 50)                    # 0.5 s at 1x = 50 frames
        key(a, pygame.K_UP)
        a.frame(0.5)
        self.assertEqual(a.frame_i, 150)                   # 2x
        key(a, pygame.K_SPACE)
        self.assertFalse(a.playing)
        key(a, pygame.K_RIGHT)                             # next command boundary
        self.assertIn(a.frame_i, a.cmd_frames)
        i = a.frame_i
        key(a, pygame.K_PERIOD)
        self.assertEqual(a.frame_i, i + 1)
        key(a, pygame.K_LEFT)
        self.assertLess(a.frame_i, i + 1)
        a.play_through()
        self.assertTrue(a.at_end)
        self.assertEqual(a._status(a.frame_i), "ARRIVED")

    def test_mouse_editor(self):
        a = self.app
        a.obstacles = set()
        a.rebuild()
        p = a.view.node_px((0, 1))
        click(a, p)                                        # add obstacle
        self.assertEqual(a.obstacles, {(0, 1)})
        click(a, p)                                        # remove again
        self.assertEqual(a.obstacles, set())
        click(a, a.view.node_px((0, 0)))                   # start node can not be blocked
        self.assertEqual(a.obstacles, set())
        click(a, a.view.node_px((1, 2)), button=3)         # right click = goal
        self.assertEqual((a.goal, a.rec.goal), ((1, 2), (1, 2)))
        click(a, a.view.node_px((2, 0)), button=2)         # middle click = start
        self.assertEqual(a.rec.start, (2, 0))
        key(a, pygame.K_e)                                 # rotate start heading
        self.assertEqual(a.rec.start_heading, grid_nav.W)

    def test_timeline_scrub(self):
        a = self.app
        tl = a.tl_rect
        click(a, (tl.centerx, tl.centery))
        self.assertAlmostEqual(a.frame_i / (len(a.rec.frames) - 1), 0.5, delta=0.01)
        a.on_event(pygame.event.Event(pygame.MOUSEBUTTONDOWN, pos=(tl.x + 5, tl.centery), button=1))
        a.on_event(pygame.event.Event(pygame.MOUSEMOTION, pos=(tl.right + 50, tl.centery), rel=(0, 0), buttons=(1, 0, 0)))
        self.assertTrue(a.at_end)                          # dragging past the end clamps
        a.on_event(pygame.event.Event(pygame.MOUSEBUTTONUP, pos=(tl.right + 50, tl.centery), button=1))
        self.assertFalse(a.scrubbing)

    def test_overlays_noise_and_grid_size(self):
        a = self.app
        key(a, pygame.K_t)
        key(a, pygame.K_b)
        self.assertFalse(a.show_true or a.show_belief)
        a.frame(0.0)
        key(a, pygame.K_3)
        self.assertEqual(sim_ui.LEVELS[a.level_i], 2)
        key(a, pygame.K_RIGHTBRACKET)
        key(a, pygame.K_EQUALS)
        self.assertEqual((a.rec.rows, a.rec.cols, a.rec.goal), (4, 4, (3, 3)))
        key(a, pygame.K_n)
        key(a, pygame.K_h)
        a.frame(0.0)
        for b in a.buttons:                                # every button works
            b.action()
            a.frame(0.0)
        if a.cap.active:
            a.cap.stop()

    def test_planner_selector_and_overlay(self):
        a = self.app
        a.rows, a.cols, a.goal = 4, 5, (3, 4)
        a.obstacles = {(1, 1), (2, 3), (0, 3)}
        seen = []
        for mode in ("grid", "twin"):
            a.set_mode(mode)
            for _ in sim_ui.missions.PLANNER_NAMES:
                key(a, pygame.K_k)                         # next planner, live
                seen.append((mode, a.spec.planner, a.rec.outcome))
                for i in range(0, len(a.rec.frames), 40):
                    a.playhead = i
                    a.frame(0.0)
                if a.spec.planner != "gridnav":
                    plan = a.rec.plan_at(len(a.rec.frames) - 1)
                    self.assertTrue(plan["expanded"] and plan["g"])     # overlay data is there
        self.assertEqual(len(seen), 12)
        self.assertTrue(all(o == "ARRIVED" for _, _, o in seen), seen)
        key(a, pygame.K_x)
        self.assertFalse(a.show_plan)
        key(a, pygame.K_j)                                 # belief model
        self.assertEqual(a.spec.belief, "nofm")

    def test_dynamic_mode(self):
        a = self.app
        a.rows, a.cols, a.goal = 5, 5, (4, 4)
        a.planner_i = sim_ui.missions.PLANNER_NAMES.index("dstar")
        a.randomize(seed=5)
        for mode in ("twin", "grid"):
            a.set_mode(mode)
            key(a, pygame.K_d)
            self.assertTrue(a.dynamic and a.spec.dynamics)
            worlds_seen = {a.rec.obstacles_at(i) for i in range(0, len(a.rec.frames), 25)}
            self.assertGreater(len(worlds_seen), 1)        # the true map really changes
            for i in range(0, len(a.rec.frames), 30):
                a.playhead = i
                a.frame(0.0)
            self.assertNotEqual(a.rec.outcome, "CRASH")
            key(a, pygame.K_d)
            self.assertFalse(a.dynamic)

    def test_results_viewer(self):
        a = self.app
        key(a, pygame.K_TAB)
        self.assertEqual(a.viewer, 0)
        a.frame(0.0)                                       # draws a chart, or the "no charts" hint
        n = len(a.chart_files())
        key(a, pygame.K_RIGHT)
        a.frame(0.0)
        self.assertEqual(a.viewer, 1 % max(1, n))
        key(a, pygame.K_TAB)
        self.assertIsNone(a.viewer)

    def test_screenshot_and_video(self):
        a = self.app
        a.playhead = 400
        a.frame(0.0)
        png = a.screenshot(os.path.join(self.tmp, "shot.png"))
        img = pygame.image.load(png)
        self.assertEqual(img.get_size(), (sim_ui.W, sim_ui.H))
        for kind in ("mp4", "gif"):
            path = os.path.join(self.tmp, "clip." + kind)
            a.cap.start(kind, path)
            a.speed_i = 5
            a.restart()
            for _ in range(40):
                a.frame(1 / 30)
            self.assertEqual(a.cap.stop(), path)
            self.assertGreater(os.path.getsize(path), 20000)


if __name__ == "__main__":
    unittest.main()

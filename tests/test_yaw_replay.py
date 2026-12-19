import csv
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from yaw_replay import FIELDS, load_log, PLOTS, Replay, tk


def generate(path, *, end=3, dropped=False, matched=True):
    cols = FIELDS + ["ys_local", "last_lock_reason"]
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        out = csv.DictWriter(f, cols)
        out.writeheader()
        row = dict.fromkeys(cols, 0)
        row.update(ys_local=1, ys_fine=1, ys_phase=2, yf_winner=2, yaw_world_target_deg=179,
                   yaw_world_deg=-179, last_lock_reason="", ys_best=72)
        tick = 0
        for i in range(21):
            row.update(ys_completed=max(i-1,0), yf_checked=int(i>0),
                       yf_last_kp=18 if i in (3,20) else 20, ys_score=72 if i in (3,20) else 65)
            for k in range(180 if i else 90):
                row.update(t_s=tick*.04, yf_time=k*.04, csv_dropped=int(dropped and i==2))
                tick+=1
                out.writerow(row)
        row.update(t_s=tick*.04, yf_time=0, ys_phase=end, ys_completed=20 if end==3 else 19,
                   yf_accepted=1, ys_score=72, yf_last_kp=18 if matched else 20, last_lock_reason="上位机停止")
        out.writerow(row)
        row.update(t_s=(tick+1)*.04, ys_phase=4,last_lock_reason="程序退出")
        out.writerow(row)


class ReplayTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/"fine.csv"

    def test_completed_with_shutdown(self):
        generate(self.path)
        h,groups,local = load_log(self.path)
        self.assertTrue(local)
        self.assertEqual(h.recommendation["yaw_pos_kp"],18)
        self.assertEqual(len(h.results),20)
        self.assertEqual(groups[20][0]["yaw_world_deg"],2)

    def test_bad_repeat_or_dropped_frames(self):
        for kwargs in [dict(matched=False),dict(dropped=True),dict(end=4)]:
            generate(self.path,**kwargs)
            h,_,_ = load_log(self.path)
            self.assertIsNone(h.recommendation)
            if kwargs.get("end")==4:
                self.assertIn("上位机停止",h.status)
                self.assertNotIn("程序退出",h.status)

    def test_incomplete_log(self):
        generate(self.path)
        lines=self.path.read_bytes().splitlines(keepends=True)
        self.path.write_bytes(b"".join(lines[:400]))
        h,groups,_=load_log(self.path)
        self.assertEqual(len(h.results),1)
        self.assertIn(2,groups)
        self.assertIsNone(h.recommendation)

    def test_plot_and_selection(self):
        generate(self.path)
        win=tk.Tk()
        self.addCleanup(win.destroy)
        a=Replay(win)
        win.update()
        a.jobs.put((self.path,load_log(self.path)))
        a.poll()
        self.assertEqual(len(a.table.get_children()),20)
        a.table.selection_set("19")
        win.update()
        self.assertEqual(a.selector.current(),19)
        for key in PLOTS:
            a.plot.set(key)
            a.redraw()
            self.assertGreater(len(a.canvas.find_all()),20)


if __name__=="__main__":
    unittest.main()

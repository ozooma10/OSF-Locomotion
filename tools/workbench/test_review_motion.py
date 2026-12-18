import json
from pathlib import Path
import tempfile
import unittest
from review_motion import evaluate, motion
from review_video import sample_map, event_tick


class ReviewTests(unittest.TestCase):
    def test_recovered_prefix_never_qualifies_missing_or_damaged_video(self):
        clip = dict(name="AD", key="m01", marker=1, frames=3, begin=2000, trigger=100000,
                    end=300000, fps=60, actualFps=60.0, maxGapMs=16.67)
        row = dict(move_x=-1, vel_x=-5, sprint=1, mm_active=1, wall_blocked=0,
                   marker=1, frame=0, time_s=0, ctrl_qpc=1)
        rows = [row,dict(row,move_x=1,vel_x=3,frame=1,time_s=.04,ctrl_qpc=400000)]
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            (root/"media.json").write_text(json.dumps(dict(mode="Visual",clockHz=10_000_000,clips=[clip])))
            def measure(points):
                (root/"m01-video-frames.jsonl").write_text("\n".join(
                    json.dumps(dict(index=i,qpc100ns=q)) for i,q in enumerate(points)))
                return evaluate(root,rows,[],"Visual")
            result=measure([1000,167667,334334])
            self.assertEqual(result["AD capture"][0],"passed")
            self.assertEqual(result["DA capture"][0],"blocked")
            for bad in ([],[1000,167667],[1000,1000,334334],[1000,327000,334334], [1000,167667,340000]):
                self.assertEqual(measure(bad)["AD capture"][0],"blocked")
            with self.assertRaises(ValueError):
                evaluate(root,rows,[],"Precision")

    def test_telemetry_continues_in_flight(self):
        rows = [{"ctrl_qpc":i, "filter_qpc":0 if i==2 else i} for i in range(1,4)]
        row, skew = next(sample_map([20100], rows, 1000))
        self.assertIs(row,rows[1])
        self.assertAlmostEqual(skew,-.01)

    def test_no_extrapolation(self):
        rows = [{"ctrl_qpc":t} for t in (10,20,30)]
        for bad in ([9],[31]):
            with self.assertRaises(ValueError):
                list(sample_map(bad, rows, 10_000_000))
        rows[1]["ctrl_qpc"] = 0
        with self.assertRaises(ValueError):
            list(sample_map([17],rows,10_000_000))

    def test_missing_trial(self):
        self.assertEqual(motion([],1,[])[0],"blocked")

    def test_moving_crossover(self):
        prev = dict(move_x=-1,vel_x=-5,sprint=1,mm_active=1,wall_blocked=0)
        after = dict(prev,move_x=1,vel_x=3)
        self.assertEqual(motion([prev,after],1,[])[0],"passed")
        self.assertEqual(motion([prev,dict(after,vel_x=1)],1,[])[0],"failed")
        self.assertEqual(motion([prev,dict(after,wall_blocked=1)],1,[])[0],"blocked")

    def test_jump_names_follow_pack_order(self):
        leg = dict(move_x=-1,vel_x=-3,mm_active=1,mm_clip=2,wall_blocked=0,cap_z=0)
        jump = [leg,dict(leg,cap_z=1.3),dict(leg,mm_clip=0)]
        names = ["M_Jump_B_Land_Run_Light", "M_Jump_F_Start", "M_Jump_LL_Start_Lfoot"]
        self.assertEqual(motion(jump,3,names)[0],"passed")
        self.assertEqual(motion(jump,3,[names[0],"other","M_Jump_RL_Start_Lfoot"])[0],"blocked")
        self.assertEqual(motion(jump,3,["M_Jump_F_Land_Stand","other",names[2]])[0],"blocked")
        self.assertEqual(motion(jump[:-1],3,names)[0],"blocked")
        self.assertEqual(motion(jump,3,["M_Jump_F_Land_Stand","other","M_Jump_F_Start_Lfoot"])[0],"blocked")

    def test_wall_anchor_is_contact(self):
        a = dict(move_x=-1,mm_active=1,wall_blocked=0,wall_brace=0,ctrl_qpc=10,sprint=1,speed_xy=5)
        b = dict(a,wall_blocked=1,wall_brace=.8,ctrl_qpc=20,speed_xy=0,ws_take=3,ws_weight=1)
        marker = {"name":"WallStop","trigger":10}
        self.assertEqual(event_tick(marker,[a,b],10_000_000),20)
        with self.assertRaises(ValueError):
            event_tick(marker,[a],10_000_000)
        self.assertEqual(motion([a,b],5,[])[0],"passed")
        self.assertEqual(motion([a,dict(b,ws_take=2)],5,[])[0],"failed")
        self.assertEqual(motion([a,dict(b,ws_weight=0)],5,[])[0],"failed")
        self.assertEqual(motion([a,dict(b,speed_xy=2)],5,[])[0],"failed")


if __name__ == "__main__":
    unittest.main()

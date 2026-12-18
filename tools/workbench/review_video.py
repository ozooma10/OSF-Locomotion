"""Build a local synchronized comparison. Requires PyAV 14+ and the original workbench pack."""
import argparse
from bisect import bisect_left
import csv
from fractions import Fraction
import hashlib
import json
import math
from pathlib import Path
import re

from analyze import clip_names
from review_motion import TRIALS, evaluate

TIMEBASE = Fraction(1, 90000)


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def need(condition, message):
    if not condition:
        raise ValueError(message)


def slowmo(source, target, clocks):
    """Remux without interpolation or re-encoding. WGC timestamps are in 100 ns units."""
    import av
    need(len(clocks) > 1 and all(a < b for a,b in zip(clocks, clocks[1:])), "Invalid capture clock")
    pts = [round((t-clocks[0]) * 4 * 90000 / 1e7) for t in clocks]
    tmp = target.with_suffix(".partial.mp4")
    with av.open(str(source)) as inp, av.open(str(tmp), "w", options={"movflags":"+faststart"}) as out:
        video = inp.streams.video[0]
        need(video.codec_context.name == "h264" and len(inp.streams) == 1, "Expected video-only H.264")
        dst = out.add_stream_from_template(video)
        dst.time_base = TIMEBASE
        index = 0
        for packet in inp.demux(video):
            if not packet.size:
                continue
            need(packet.pts == packet.dts and index < len(pts), "Unmapped or reordered picture")
            packet.time_base = TIMEBASE
            packet.pts = packet.dts = pts[index]
            packet.duration = (pts[index+1] - pts[index] if index+1 < len(pts) else pts[-1]-pts[-2])
            packet.stream = dst
            out.mux(packet)
            index += 1
        need(index == len(pts), "Incomplete recording")
    with av.open(str(tmp)) as check:
        check.streams.video[0].codec_context.thread_type = "AUTO"
        times = [float(frame.pts * frame.time_base) for frame in check.decode(video=0)]
    need(len(times) == len(pts) and all(abs(t-p/90000) < .0001 for t,p in zip(times,pts)),
         "Decoded timestamps differ from the recording")
    tmp.replace(target)


def sample_map(stamps, rows, hz):
    # The movement filter yields in flight. Controller samples persist across takeoff and landing.
    timed = [(round(row["ctrl_qpc"] * 1e7 / hz), row) for row in rows]
    need(timed and timed[0][0] <= stamps[0] and timed[-1][0] >= stamps[-1], "Incomplete telemetry overlap")
    q = [t for t,_ in timed]
    need(q[0] > 0 and all(x < y for x,y in zip(q,q[1:])), "Missing or out-of-order controller clock")
    for tick in stamps:
        j = bisect_left(q,tick)
        k = min({max(0,j-1),j},key=lambda n: abs(q[n]-tick))
        yield timed[k][1], (q[k]-tick)/10000


def event_tick(clip, rows, hz):
    if clip["name"] == "WallStop":
        hit = next((r for r in rows if r["wall_blocked"] and r["wall_brace"] >= .25), None)
        need(hit, "No wall event")
        return int(hit["ctrl_qpc"] * 1e7 / hz)
    return round(clip["trigger"] * 1e7 / hz)


def bundle(folder, out, pack, names, allow_partial=False):
    index = load(folder/"media.json")
    receipt = load(folder/"media-receipt.json")
    job = load(folder/"job.json")
    outcome = load(folder/"result.json")
    partial = len(index["clips"]) < len(TRIALS)
    need(not partial or (allow_partial and index["clips"] and job["status"] == "blocked"),
         "Expected a complete run. Use --with-interrupted after a complete run to inspect a blocked subset.")
    need(digest(folder/"media.json") == receipt["indexHash"] and receipt["job"] == job["id"] and
         receipt["runner"] == job["runnerId"] and receipt["clips"] == len(index["clips"]) and
         index["id"] in job["scriptArgs"] and index["mode"] in job["scriptArgs"] and
         index["id"] == outcome["captureId"] and outcome["temporaryCleanup"]["status"] == "removed", "Unverified run")
    staged = {f["path"]:f["rawSha256"] for f in job["files"]}
    dll = outcome["workbenchSha256"].lower()
    need(staged["build/packed-workbench/bin/OSF Locomotion.dll"] == dll
         and staged["build/release/dist/SFSE/Plugins/OSF/Locomotion/Locomotion.ozzpack"] == outcome["packSha256"].lower() == digest(pack),
         "Motion library or DLL differs")
    traces = list(folder.glob("locomotion_*.csv"))
    need(len(traces) == 1 and len(list(folder.glob("perf_*.json"))) == 1, "Missing or ambiguous trace")
    with traces[0].open(newline="",encoding="utf-8-sig") as f:
        rows = [{k:float(v) for k,v in r.items() if k not in ("mm_upper_owner","mm_lower_owner","mm_yield_reason")}
                for r in csv.DictReader(f)]
    need(rows and all(b["frame"] == a["frame"]+1 and b["time_s"] > a["time_s"]
         for a,b in zip(rows, rows[1:])) and all(math.isfinite(v) for r in rows for v in r.values()), "Invalid trace")
    need(tuple(c["name"] for c in index["clips"]) == TRIALS[:len(index["clips"])], "Missing requested trial")
    if not partial:
        report = load(folder/"workbench.json")
        need(len(rows)==report["frames"] and dll==report["sha256"], "Mismatched recorded score")
    current = evaluate(folder,rows,names,index["mode"])
    output = out / job["id"]
    need(re.fullmatch("[a-f0-9]{32}",job["id"]), "Invalid job ID")
    output.mkdir(parents=True,exist_ok=True)
    result = dict(id=job["id"],runner=job["runnerId"],mode=index["mode"],status=job["status"],
                  dll=dll,samples=len(rows),partial=partial,clips=[])
    hz = index["clockHz"]
    for i,clip in enumerate(index["clips"],1):
        key = f"m{i:02d}"
        need(clip["key"]==key and clip["marker"]==i and staged["media/OSFTestInput.exe"]==clip["recorderHash"],
             "Wrong recording identity")
        src = folder/(key+".mp4")
        need(src.stat().st_size==clip["bytes"] and digest(src)==clip["sha256"], "Media integrity failure")
        frames = [json.loads(line) for line in (folder/(key+"-video-frames.jsonl")).read_text().splitlines()]
        need([x["index"] for x in frames]==list(range(clip["frames"])), "Invalid frame indices")
        stamps = [x["qpc100ns"] for x in frames]
        subset = [r for r in rows if r["marker"]==i]
        trigger = event_tick(clip,subset,hz)
        need(stamps[0] < trigger < stamps[-1], "Action outside video")
        file = output / (clip["name"]+"-quarter.mp4")
        slowmo(src,file,stamps)
        data = []
        for n,(r,error) in enumerate(sample_map(stamps,subset,hz)):
            data.append([round((stamps[n]-trigger)/1e4,3), int(r["frame"]),round(error,3), int(r["mm_clip"]),
                         r["speed_xy"], r["lf_spd_xy"], r["rf_spd_xy"], r["wall_brace"], r["cap_z"]-subset[0]["cap_z"],
                         r["move_x"], r["move_y"], r["mm_frame"], r["mm_rate"],r["lf_wz"]-r["cap_z"],r["rf_wz"]-r["cap_z"],
                         int(r["air_phase"]), int(r["wall_blocked"]),r["ws_weight"], int(r["ws_take"])])
        fields = "relativeMs frame nearestMs clip speed leftSpeed rightSpeed brace height x y pose rate leftHeight rightHeight air blocked wallWeight wallTake".split()
        with file.with_suffix(".csv").open("w",newline="",encoding="utf-8") as f:
            w=csv.writer(f)
            w.writerow(["index","wgc100ns",*fields])
            w.writerows([n,t,*row] for n,(t,row) in enumerate(zip(stamps,data)))
        active = [t for t in stamps if clip["begin"]*1e7/hz <= t <= clip["end"]*1e7/hz]
        need(len(active)>2,"Missing action frames")
        fps = round((len(active)-1)*1e7/(active[-1]-active[0]),2)
        worst = round(max(b-a for a,b in zip(active,active[1:]))/1e4,2)
        skew = round(max(abs(row[2]) for row in data),2)
        stats = dict(name=clip["name"],path=file.relative_to(out).as_posix(),width=clip["width"],height=clip["height"],
              count=len(stamps),fps=fps,overall=clip["actualFps"],maxGap=worst,skew=skew,
              targetFrameShortfall=max(0,round((stamps[-1]-stamps[0])*clip["fps"]/1e7)+1-len(stamps)),
              codec=clip["codec"],target=clip["fps"],verified=digest(file),
              timing=current[clip["name"]+" capture"][0],motion=current[clip["name"]][0])
        print(job["runnerId"],clip["name"],len(stamps),fps,"max gap",worst,"nearest",skew,flush=True)
        result["clips"].append(dict(**stats,rows=data))
    return result


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--pack",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--with-interrupted", action="store_true", help="Also show recovered markers from subsequent blocked runs")
    p.add_argument("runs",nargs="+",type=Path)
    args=p.parse_args()
    names=clip_names(args.pack)
    results=[bundle(d,args.out,args.pack,names,args.with_interrupted and i>0) for i,d in enumerate(args.runs)]
    report={"runs":results,"names":names}
    template=Path(__file__).with_name("review.html").read_text(encoding="utf-8")
    data=json.dumps(report,separators=(",",":"),allow_nan=False).replace("<","\\u003c")
    (args.out/"index.html").write_text(template.replace("/*DATA*/",data),encoding="utf-8")
    for run in results:
        for clip in run["clips"]:
            del clip["rows"]
    (args.out/"coverage.json").write_text(json.dumps(results,indent=2),encoding="utf-8")


if __name__=="__main__":
    main()

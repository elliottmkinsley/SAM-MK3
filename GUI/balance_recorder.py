"""Read-only USB balance recorder. Start this before selecting Balance on the iPad."""
import argparse
import csv
from datetime import datetime
from pathlib import Path
import struct
import time
from nano_tune_client import NanoTuneClient, list_ports

SAMPLE = struct.Struct("<I3H12h18B")
FIELDS = ("ms attempt dwell_ms hold_ms pitch roll gx gy pitch_pd roll_pd shift spacing trim sole "
          "reach_fr reach_bl state gate support led lift_fr lift_bl catch_fr catch_bl flags imu_age_ms "
          "fl_upper fl_lower fr_upper fr_lower bl_upper bl_lower br_upper br_lower").split()
STATES = {0:"Start", 3:"Finish", 15:"Level", 16:"Lift", 17:"Lower", 18:"Abort",
          19:"Sole test", 20:"Replant", 21:"Relevel", 255:"Stopped"}
FLAG_NAMES = "stable returning recalling support_reject probe_bl confirming save_pending sole_passed".split()
MASK = 0xffffffff


FAULTS=["none","imu_unavailable","imu_stale","invalid_motion","tilt_limit","rate_limit","loop_delay"]
DIAGNOSTICS=["abort_reason","abort_imu_age_ms","tested_trim","placement_result","fr_limits","bl_limits","fr_recovery_ms","bl_recovery_ms"]
LIMITS=["sample_count","bias","peak_tilt","rotation","effort","settling","score","repeatability"]
DECISIONS=["outside_limits","mean_bias","probe_limits","confirm","accepted","ranked_accepted",
           "ranked_retest_failed","replant"]


def placement(row):
    gate=row["gate"]
    if row["state"]==18 and gate&128:
        code=gate&127
        row["abort_reason"]=FAULTS[code] if code<len(FAULTS) else "unknown"
        if "dwell_ms" in row:
            row["abort_imu_age_ms"]=row["dwell_ms"]
            row["dwell_ms"]=0
        row["gate"]=0
    if row["state"]==16 and gate&64:
        row["gate"]=gate&63
        row["placement_result"]="ranked_load"
    if row["state"] in (19,20) and gate&128:
        row["tested_trim"]=(gate&15)-6
        row["placement_result"]=DECISIONS[(gate>>4)&7]
        for side,key in enumerate(("fr_limits","bl_limits")):
            row[key]="|".join(label for bit,label in enumerate(LIMITS)
                              if row["hold_ms"]&(1<<(8*side+bit)))
        if "dwell_ms" in row:
            for k,field in enumerate(("fr_recovery_ms","bl_recovery_ms")):
                ms=((row["dwell_ms"]>>(8*k))&255)*10
                if ms: row[field]=ms
            row["dwell_ms"]=0
        row["hold_ms"]=row["gate"]=0
    return row


def decode(payload):
    if len(payload)<8 or (len(payload)-8)%SAMPLE.size or len(payload)>216:
        raise ValueError("Unexpected balance telemetry packet")
    first, head = struct.unpack_from("<II", payload)
    rows = []
    for index, sample in enumerate(SAMPLE.iter_unpack(payload[8:])):
        row = dict(zip(FIELDS, sample))
        for field in FIELDS[4:16]:
            row[field] /= 10 if field in ("gx","gy") else 100
        row["seq"] = (first+index)&MASK
        row["phase"] = STATES.get(row["state"], "Unknown")
        if row["state"]==16:
            if row["flags"]&2: row["phase"]="Return"
            elif row["led"]==8: row["phase"]="Catch"
            elif row["led"]==7: row["phase"]="Support"
            elif row["hold_ms"]: row["phase"]="Full hold"
            elif row["dwell_ms"]: row["phase"]="Checkpoint"
        row["probe"] = ("BL" if row["flags"]&16 else "FR") if row["state"]==19 else ""
        for bit,key in enumerate(FLAG_NAMES):
            row[key]=(row["flags"]>>bit)&1
        rows.append(placement(row))
    return first, head, rows


def report(path):
    # Separate charts keep actual attempts legible even in long sessions.
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    groups = {}
    with path.open(newline="") as src:
        for r in csv.DictReader(src):
            groups.setdefault((r["session"],r["attempt"]),[]).append(r)
    for (session,attempt), rows in groups.items():
        start=int(rows[0]["ms"])
        ts=[((int(r["ms"])-start)&MASK)/1000 for r in rows]
        fig, axes=plt.subplots(6,1,figsize=(13,11),sharex=True,layout="constrained")
        for ax,keys,label in zip(axes,[("lift_fr","lift_bl"),("pitch","roll"),("pitch_pd","roll_pd"),
                                     ("sole","trim"),("reach_fr","reach_bl"),("catch_fr","catch_bl")],
                                 ["Lift command (%)","Tilt (deg)","Correction (deg)","FL sole / trim (deg)","Reach (deg)","Catch command (%)"]):
            for key,color in zip(keys,["#126c83","#c45927"]):
                if key not in rows[0]: continue
                ax.plot(ts,[float(r[key]) for r in rows],lw=1.3,label=key.upper().replace("_"," "),color=color)
            for i,r in enumerate(rows[1:],1):
                if int(r["lost"]): ax.axvspan(ts[i-1],ts[i],color="gray",alpha=.25)
            ax.set_ylabel(label)
            if not ax.lines: ax.set_visible(False)
            else: ax.legend(loc="upper left",ncol=2,fontsize=8)
            ax.grid(alpha=.17)
        # Mark each test by the leg that lifts. Shade local recoveries separately.
        for phase,color in [("Sole test","#2a94b4"),("Return","#a553a1"),("Relevel","#ce9135")]:
            start_idx=None
            for i in range(len(rows)+1):
                active=i<len(rows) and rows[i]["phase"]==phase
                switched=(active and phase=="Sole test" and start_idx is not None
                          and (int(rows[i]["flags"])^int(rows[start_idx]["flags"]))&16)
                if (not active or switched) and start_idx is not None:
                    end=ts[min(i,len(rows)-1)]
                    for ax in axes:
                        ax.axvspan(ts[start_idx],end,color=color,alpha=.10)
                    label=phase if phase!="Sole test" else ("BL" if int(rows[start_idx]["flags"])&16 else "FR")
                    axes[3].text((ts[start_idx]+end)/2,.05,label,transform=axes[3].get_xaxis_transform(),
                                 ha="center",fontsize=7,color=color,rotation=90)
                    start_idx=None
                if active and start_idx is None: start_idx=i
        best=max(int(r["hold_ms"]) for r in rows)/1000
        source="Backup (~1 Hz)   /   " if "seq" not in rows[0] else ""
        axes[0].set_title(f"{source}Session {session}   /   Attempt {attempt}      Longest full hold {best:.2f} s",loc="left")
        axes[-1].set_xlabel("Seconds from first recorded sample")
        fig.savefig(path.with_name(f"{path.stem}_s{session}_a{attempt}.png"),dpi=125)
        plt.close(fig)
    print(f"Saved {len(groups)} attempt charts beside {path}")


SNAPSHOT=struct.Struct("<HHHbbb7B")


def download_backup(client,path):
    samples=[]
    while True:
        pkt=client._exchange(0x42,bytes([len(samples)]),expected_types={0x43},timeout_s=1)
        if not pkt or len(pkt[1])<3:
            raise RuntimeError("No onboard archive response. Check firmware and USB.")
        n,offset,pending=pkt[1][:3]
        if pending:
            raise RuntimeError("Save pending. Leave robot in Stand, then retry.")
        if n>60 or offset!=len(samples) or (len(pkt[1])-3)%16:
            raise ValueError("Invalid archive header")
        batch=list(SNAPSHOT.iter_unpack(pkt[1][3:]))
        samples.extend(batch)
        if len(samples)==n: break
        if not batch or len(samples)>n: raise ValueError("Incomplete archive")
    if not samples:
        print("No balance recording stored yet.")
        return False
    print(f"Downloading compact power-off backup to {path}")
    with path.open("x",newline="") as dest:
        writer=csv.DictWriter(dest,fieldnames=["session","ms","attempt","hold_ms","pitch","roll",
            "sole","state","lift_fr","lift_bl","catch_fr","catch_bl","flags","gate","phase","lost",*FLAG_NAMES,*DIAGNOSTICS])
        writer.writeheader()
        for age,attempt,hold,pitch,roll,sole,state,fr,bl,cfr,cbl,flags,gate in samples:
            phase="Return" if flags&2 else STATES.get(state,"Unknown")
            writer.writerow(placement(dict(session=1,ms=samples[0][0]-age,attempt=attempt,hold_ms=hold,
                pitch=pitch/10,roll=roll/10,sole=sole/10,state=state,lift_fr=fr,lift_bl=bl,
                catch_fr=cfr,catch_bl=cbl,flags=flags,gate=gate,phase=phase,lost=0,
                **{key:(flags>>i)&1 for i,key in enumerate(FLAG_NAMES)})))
    return True


def capture(client, path, seconds=0, download=False):
    cursor=session=errors=0
    seen=ended=fresh=False
    initial_head=None
    last=origin=time.monotonic()
    with path.open("x",newline="") as dest:
        writer=csv.DictWriter(dest,fieldnames=["session","seq","lost","phase","probe",*FLAG_NAMES,*FIELDS,*DIAGNOSTICS])
        writer.writeheader()
        if download: print(f"Downloading RAM recording to {path}")
        else: print(f"Recording to {path}\nTap Balance in the app. Ctrl+C ends recording only.")
        try:
            while not seconds or time.monotonic()-origin<seconds:
                # A one-sample response can stall on USB. Retry with one
                # previously received frame and discard only verified overlap.
                overlap=download and seen and errors>0
                request=(cursor-1)&MASK if overlap else cursor
                pkt=client._exchange(0x40, struct.pack("<I",request), expected_types={0x41},timeout_s=.45)
                if not pkt:
                    errors+=1
                    if errors>=4:
                        raise RuntimeError("No telemetry. Check USB and the balance firmware version.")
                    continue
                errors=0
                first,head,rows=decode(pkt[1])
                if overlap and first==request and rows:
                    rows=rows[1:]
                    first=cursor
                if initial_head is None: initial_head=head
                fresh |= head!=initial_head
                missing=(first-cursor)&MASK
                if missing: print(f"Gap of {missing} samples before sequence {first}")
                for row in rows:
                    if not seen or ended:
                        session+=1
                    seen=True
                    ended=row["state"]==255
                    writer.writerow(dict(row,session=session,lost=missing))
                    missing=0
                    if time.monotonic()-last>=1 or ended:
                        print(f"Attempt {row['attempt']}  {row['phase']}  FR {row['lift_fr']}%  "
                              f"BL {row['lift_bl']}%  hold {row['hold_ms']/1000:.2f}s")
                        last=time.monotonic()
                        dest.flush()
                cursor=(first+len(rows))&MASK
                if cursor==head:
                    if download: break
                    if fresh and ended and time.monotonic()-last>3: break
                    time.sleep(.04)
        except KeyboardInterrupt:
            pass
    return seen


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--download",action="store_true",help="Fetch onboard data and exit")
    ap.add_argument("--port",help="Nano USB port, for example COM5")
    ap.add_argument("--seconds",type=float,default=0)
    ap.add_argument("--report",type=Path,help="Regenerate charts from CSV without a robot")
    args=ap.parse_args()
    if args.report:
        report(args.report)
        return
    client=NanoTuneClient()
    if not client.available: raise SystemExit("Install pyserial to record.")
    ports=[p.device for p in list_ports.comports() if p.vid in (0x2341,0x2a03)]
    if not args.port and len(ports)!=1:
        raise SystemExit("Connect the Nano or specify --port COM5.")
    path=Path(__file__).resolve().parent/"balance_logs"/datetime.now().strftime("balance_%Y%m%d_%H%M%S.csv")
    path.parent.mkdir(exist_ok=True)
    try:
        if not client.connect(args.port or ports[0]):
            raise SystemExit(client.last_error or "Nano handshake failed.")
        if args.download:
            pkt=client._exchange(0x40,bytes(4),expected_types={0x41},timeout_s=1)
            if not pkt: raise RuntimeError("No response from recorder")
            if decode(pkt[1])[2]:
                seen=capture(client,path,download=True)
            else:
                path=path.with_name(path.stem+"_backup.csv")
                seen=download_backup(client,path)
        else:
            seen=capture(client,path,args.seconds)
    finally:
        client.close()
    if seen: report(path)


if __name__=="__main__":
    main()

"""Client for a live run of the motion-demo service: sends DoCommands, follows a
routine through status, and saves overview-cam stills, timings and the base's
track.

Environment: VIAM_API_KEY, VIAM_API_KEY_ID, VIAM_PART_ID. It never prints ids
or addresses. Needs the Viam Python SDK (pip install viam-sdk).

  live_run.py do '{"command": "list"}'
  live_run.py watch '{"command": "run", "routine": "wave"}' <outdir> <prefix> <seconds between stills>
  live_run.py stoptest <routine> <seconds before stop> <out.json>
  live_run.py joints | still <path> | world '<json>' | move <arm> '<degrees>'
"""
import asyncio, json, os, sys, time
from viam.rpc.dial import DialOptions
from viam.app.viam_client import ViamClient
from viam.robot.client import RobotClient
from viam.components.arm import Arm
from viam.components.camera import Camera
from viam.components.base import Base
from viam.components.movement_sensor import MovementSensor
from viam.components.generic import Generic as GenericComponent
from viam.services.generic import Generic as GenericService

LIMBS = ["left-arm", "right-arm", "torso", "head"]

async def connect():
    opts = DialOptions.with_api_key(os.environ["VIAM_API_KEY"], os.environ["VIAM_API_KEY_ID"])
    app = await ViamClient.create_from_dial_options(opts)
    part = await app.app_client.get_robot_part(os.environ["VIAM_PART_ID"])
    fqdn = part.fqdn
    app.close()
    return await RobotClient.at_address(fqdn, RobotClient.Options(dial_options=opts))

async def still(robot, path, cam="overview-cam"):
    c = Camera.from_robot(robot, cam)
    imgs, _ = await c.get_images()
    for im in imgs:
        mt = str(getattr(im, "mime_type", ""))
        if "jpeg" in mt or "png" in mt:
            ext = "png" if "png" in mt else "jpg"
            p = f"{path}.{ext}"
            open(p, "wb").write(im.data)
            return p
    raise RuntimeError("no color image: " + str([getattr(i, "mime_type", None) for i in imgs]))

async def main():
    robot = await connect()
    try:
        cmd = sys.argv[1]
        if cmd == "do":
            svc = GenericService.from_robot(robot, "motion-demo")
            print(json.dumps(await svc.do_command(json.loads(sys.argv[2])), indent=1))
        elif cmd == "joints":
            for n in LIMBS:
                a = Arm.from_robot(robot, n)
                jp = await a.get_joint_positions()
                ep = await a.get_end_position()
                print(n, [round(v, 2) for v in jp.values], "end", [round(v, 1) for v in (ep.x, ep.y, ep.z)])
        elif cmd == "kin":
            for n in LIMBS:
                a = Arm.from_robot(robot, n)
                try:
                    k = await a.get_kinematics()
                    fmt, data = k[0], k[1]
                    open(f"{sys.argv[2]}/{n}.kin", "wb").write(data)
                    print(n, fmt, len(data), "bytes")
                except Exception as e:
                    print(n, "ERROR", str(e)[:200])
        elif cmd == "still":
            print(os.path.basename(await still(robot, sys.argv[2], *(sys.argv[3:4]))))
        elif cmd == "world":
            w = GenericComponent.from_robot(robot, "world")
            print(json.dumps(await w.do_command(json.loads(sys.argv[2])), default=str)[:1500])
        elif cmd == "basecmd":
            b = Base.from_robot(robot, "base")
            print(json.dumps(await b.do_command(json.loads(sys.argv[2])), default=str)[:3000])
        elif cmd == "move":
            from viam.proto.component.arm import JointPositions
            a = Arm.from_robot(robot, sys.argv[2])
            await a.move_to_joint_positions(JointPositions(values=json.loads(sys.argv[3])))
            ep = await a.get_end_position()
            print("end", [round(v, 1) for v in (ep.x, ep.y, ep.z)])
        elif cmd == "stoptest":
            # start a routine, stop it after a wait, and timestamp every call; args: routine, seconds to wait, out json
            import datetime
            def now():
                return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="milliseconds")
            svc = GenericService.from_robot(robot, "motion-demo")
            arms = {n: Arm.from_robot(robot, n) for n in LIMBS}
            async def joints():
                return {n: [round(v, 2) for v in (await a.get_joint_positions()).values] for n, a in arms.items()}
            log = []
            async def call(label, command):
                sent = now(); t = time.time()
                reply = await svc.do_command(command)
                log.append({"what": label, "command": command, "sent_utc": sent, "answered_utc": now(),
                            "seconds": round(time.time() - t, 3), "reply": reply})
                return reply
            await call("run", {"command": "run", "routine": sys.argv[2]})
            await asyncio.sleep(float(sys.argv[3]))
            st = await call("status before stop", {"command": "status"})
            log.append({"what": "joints before stop", "read_utc": now(), "joints_deg": await joints()})
            await call("stop", {"command": "stop"})
            await call("status after stop", {"command": "status"})
            for wait in (0.0, 2.0, 2.0):
                await asyncio.sleep(wait)
                log.append({"what": "joints after stop", "read_utc": now(), "joints_deg": await joints()})
            json.dump(log, open(sys.argv[4], "w"), indent=1)
            for e in log:
                print(e["what"], e.get("sent_utc") or e.get("read_utc"), e.get("seconds", ""),
                      (e.get("reply") or {}).get("state", ""), (e.get("reply") or {}).get("stopped", ""),
                      (e.get("joints_deg") or {}).get("right-arm", ""))
        elif cmd == "watch":
            # run a routine, poll status, save stills; args: routine json, outdir, prefix, still interval
            svc = GenericService.from_robot(robot, "motion-demo")
            out, prefix, every = sys.argv[3], sys.argv[4], float(sys.argv[5])
            t0 = time.time()
            reply = await svc.do_command(json.loads(sys.argv[2]))
            log = {"command": json.loads(sys.argv[2]), "reply": reply, "reply_seconds": round(time.time() - t0, 3), "stills": []}
            print("reply in", log["reply_seconds"], "s:", json.dumps(reply))
            n, last_still, last_step = 0, 0.0, None
            imu = MovementSensor.from_robot(robot, "imu")
            log["base_track"] = []
            async def track(label):
                try:
                    o = await imu.get_orientation(); pos, _ = await imu.get_position()
                    log["base_track"].append({"t_s": round(time.time() - t0, 1), "at": label, "heading_deg": round(o.theta, 1),
                                              "north_m": round(pos.latitude * 111320, 3), "east_m": round(pos.longitude * 111320, 3)})
                except Exception as e:
                    log["base_track"].append({"at": label, "error": str(e)[:100]})
            while True:
                st = await svc.do_command({"command": "status"})
                if st.get("step") != last_step:
                    await track(f'start of step {int(st["step"])}: {st["step_name"]}')
                if st.get("step") != last_step:
                    last_step = st.get("step")
                    print(f'  [{time.time()-t0:6.1f}s] step {int(st["step"])}/{int(st["steps"])} {st["step_name"]}', flush=True)
                if time.time() - last_still >= every:
                    last_still = time.time()
                    n += 1
                    try:
                        p = await still(robot, f"{out}/{prefix}-{n:02d}")
                        log["stills"].append({"file": os.path.basename(p), "t_s": round(time.time() - t0, 1), "step": st.get("step"), "step_name": st.get("step_name")})
                    except Exception as e:
                        print("  still failed:", str(e)[:120])
                if st["state"] != "running":
                    break
                await asyncio.sleep(0.5)
            log["wall_seconds"] = round(time.time() - t0, 1)
            await track("after the routine")
            log["final_status"] = st
            p = await still(robot, f"{out}/{prefix}-end")
            log["stills"].append({"file": os.path.basename(p), "t_s": log["wall_seconds"], "step_name": "after the routine"})
            json.dump(log, open(f"{out}/{prefix}.json", "w"), indent=1)
            print("final:", st["state"], "error:", st["last_error"], "wall", log["wall_seconds"], "s, stills", len(log["stills"]))
    finally:
        await robot.close()

if __name__ == "__main__":
    asyncio.run(main())

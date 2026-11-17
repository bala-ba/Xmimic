"""Screen named Tiangong LAFAN1 CSVs for quiet standing; never modify policy config."""
import argparse
import csv
import hashlib
import html
import json
import os
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'sdk'))
from policy.instant_track.runtime import SERIAL_JOINT_NAMES


def load_csv(path):
    comments, metadata = [], {}
    with path.open(encoding='utf-8-sig') as stream:
        for line in stream:
            if line.startswith('#'):
                comments.append(line.rstrip())
                key, sep, value = line[1:].partition(':')
                if sep:
                    metadata[key.strip()] = value.strip()
            elif line.strip():
                header = next(csv.reader([line.strip()]))
                break
        raw = np.loadtxt(stream, delimiter=',', ndmin=2)
    cols = ['time','root_x','root_y','root_z','root_qx','root_qy','root_qz','root_qw']
    cols += ['dof_'+name for name in SERIAL_JOINT_NAMES]
    raw = raw[:, [header.index(name) for name in cols]]
    fps = float(metadata['sample_rate'])
    if not np.isfinite(raw).all() or not np.allclose(raw[:,0]-raw[0,0], np.arange(len(raw))/fps, atol=1.1e-6):
        raise ValueError(f'Invalid data/timing: {path}')
    return raw, fps, cols


def candidates(path):
    raw, fps, _ = load_csv(path)
    p, q = raw[:,1:4], raw[:,8:]
    R = Rotation.from_quat(raw[:,4:8]).as_matrix()
    dp, dq = np.gradient(p, 1/fps, axis=0), np.gradient(q, 1/fps, axis=0)
    omega = Rotation.from_matrix(R[2:]@R[:-2].transpose(0,2,1)).as_rotvec()*fps/2
    omega = np.concatenate((omega[:1],omega,omega[-1:]))
    tilt = np.rad2deg(np.arccos(np.clip(R[:,2,2],-1.,1.)))
    speed = np.linalg.norm(dp[:,:2],axis=1)
    legs = np.sqrt(np.mean(dq[:,:12]**2,axis=1))
    arms = np.sqrt(np.mean(dq[:,15:]**2,axis=1))
    # Pose penalty distinguishes quiet T-poses/gestures from relaxed standing.
    neutral = np.sqrt(np.mean(q[:,[15,16,18,22,23,25]]**2,axis=1))
    rows = []
    for seconds in (2.,3.,5.):
        n = round(seconds*fps)+1
        starts = np.arange(round(fps), len(raw)-n-round(fps)+1, max(1,round(fps*.25)))
        if not len(starts):
            continue
        idx = starts[:,None]+np.arange(n)
        p95 = lambda x: np.quantile(x[idx], .95, axis=1)
        vals = dict(root_speed_p95=p95(speed), root_omega_p95=p95(np.linalg.norm(omega,axis=1)),
                    leg_speed_rms_p95=p95(legs), arm_speed_rms_p95=p95(arms),
                    tilt_max=tilt[idx].max(axis=1), height_min=p[idx,2].min(axis=1),
                    knee_max=q[idx][:,:,[3,9]].max(axis=(1,2)),
                    arm_pose_rms=np.mean(neutral[idx],axis=1),
                    root_drift=np.linalg.norm(p[starts+n-1,:2]-p[starts,:2],axis=1),
                    seam_joint_rms=np.sqrt(np.mean((q[starts+n-1]-q[starts])**2,axis=1)),
                    seam_joint_max=np.abs(q[starts+n-1]-q[starts]).max(axis=1))
        valid = ((vals['root_speed_p95'] < .08) & (vals['root_omega_p95'] < .25)
                 & (vals['leg_speed_rms_p95'] < .35) & (vals['arm_speed_rms_p95'] < .65)
                 & (vals['tilt_max'] < 12.) & (vals['height_min'] > .85)
                 & (vals['knee_max'] < .9) & (vals['arm_pose_rms'] < .75))
        score = (vals['root_speed_p95']/.03 + vals['leg_speed_rms_p95']/.15
                 + vals['arm_speed_rms_p95']/.3 + vals['root_omega_p95']/.15
                 + vals['seam_joint_rms']/.1 + vals['arm_pose_rms']/.5)
        for i in np.where(valid)[0]:
            row = dict(source=str(path), clip=path.stem, start_frame=int(starts[i]),
                       end_frame=int(starts[i]+n-1), start_s=float(raw[starts[i],0]),
                       end_s=float(raw[starts[i]+n-1,0]), duration_s=seconds, fps=fps,
                       score=float(score[i]))
            row.update({k:float(v[i]) for k,v in vals.items()})
            rows.append(row)
    return rows, len(raw), fps


def review_and_export(rows, out, render=False):
    # FK/contact geometry screening only; this does not step physics or run a policy.
    os.environ.setdefault('MUJOCO_GL', 'egl')
    import mujoco as mj
    import joblib
    from scipy.spatial import ConvexHull
    from PIL import Image, ImageDraw
    model = mj.MjModel.from_xml_path(str(ROOT/'sdk/policy/sdk_a_to/scene_unitree_visual.xml'))
    data = mj.MjData(model)
    qa = np.array([model.joint(n).qposadr[0] for n in SERIAL_JOINT_NAMES])
    feet = [model.body(f'ankle_roll_{s}_link').id for s in ('l','r')]
    torso = model.body('waist_pitch_link').id
    pelvis = model.body('pelvis').id
    wrists = [model.body(f'wrist_roll_{s}_link').id for s in ('l','r')]
    meshes = []
    for s in ('l','r'):
        geom = model.geom(f'ankle_roll_{s}_link_collision').id
        mesh = model.geom_dataid[geom]
        a, n = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
        vertices = model.mesh_vert[a:a+n].copy()
        meshes.append((geom, vertices[ConvexHull(vertices).vertices]))
    out.mkdir(parents=True, exist_ok=True)
    renderer = mj.Renderer(model, height=480, width=480) if render else None
    panels = []

    def pose(row):
        data.qpos[:3] = row[1:4]
        data.qpos[3:7] = row[[7,4,5,6]]
        data.qpos[qa] = row[8:]
        mj.mj_kinematics(model, data)
        mj.mj_comPos(model, data)

    def picture(row, azimuth):
        # Fix global xy/yaw for comparable previews only; exported data is unchanged.
        r = row.copy()
        R = Rotation.from_quat(r[4:8])
        yaw = np.arctan2(R.as_matrix()[1,0], R.as_matrix()[0,0])
        r[1:3] = 0.
        r[4:8] = (Rotation.from_euler('z',-yaw)*R).as_quat()
        pose(r)
        camera = mj.MjvCamera()
        camera.lookat[:] = [0,0,1.]
        camera.distance, camera.azimuth, camera.elevation = 2.75, azimuth, -12
        renderer.update_scene(data, camera=camera)
        return Image.fromarray(renderer.render())

    for rank, row in enumerate(rows, 1):
        path = Path(row['source'])
        raw, fps, header = load_csv(path)
        clip = raw[row['start_frame']:row['end_frame']+1].copy()
        positions, heights, margins, tilts, wrist_z = [], [], [], [], []
        for frame in clip:
            pose(frame)
            verts = [v@data.geom_xmat[g].reshape(3,3).T+data.geom_xpos[g] for g,v in meshes]
            heights.append([v[:,2].min() for v in verts])
            positions.append(data.xpos[feet].copy())
            hull = ConvexHull(np.concatenate(verts)[:,:2])
            com = data.subtree_com[pelvis,:2]
            margins.append(float(-np.max(hull.equations[:,:2]@com+hull.equations[:,2])))
            tilts.append(np.rad2deg(np.arccos(np.clip(data.xmat[torso].reshape(3,3)[2,2],-1.,1.))))
            wrist_z.append(float(np.max(data.xpos[wrists,2]-data.xpos[torso,2])))
        foot_v = np.linalg.norm(np.gradient(positions,1/fps,axis=0),axis=2)
        heights = np.asarray(heights)
        fk = dict(foot_speed_p95=float(np.quantile(foot_v,.95)),
                  foot_height_difference_max=float(np.abs(np.diff(heights,axis=1)).max()),
                  sole_height_min=float(heights.min()), sole_height_max=float(heights.max()),
                  com_support_margin_min=float(min(margins)), torso_tilt_max=float(max(tilts)),
                  wrist_above_waist_max=float(max(wrist_z)))
        fk['passed'] = (fk['foot_speed_p95'] < .08 and fk['foot_height_difference_max'] < .04
                        and fk['com_support_margin_min'] > -.01 and fk['torso_tilt_max'] < 20.
                        and fk['wrist_above_waist_max'] < .15)
        fk['sdk3_ground_z_offset_m'] = .005-fk['sole_height_min']
        row['fk'] = fk
        name = f"lafan_stand_{row['clip']}_f{row['start_frame']}_{row['end_frame']}"
        dest = out/name
        dest.mkdir(exist_ok=True)
        row['artifact_directory'] = str(dest.resolve())
        row['source_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
        local = clip.copy()
        local[:,0] = np.arange(len(local))/fps
        with (dest/(name+'.csv')).open('w') as stream:
            stream.write(f'# sample_rate: {fps}\n# source: {path}\n# source_frames_0_based_inclusive: {row["start_frame"]}..{row["end_frame"]}\n')
            stream.write(','.join(header)+'\n')
            np.savetxt(stream,local,delimiter=',',fmt='%.9f')
        joblib.dump({name:dict(root_trans_offset=clip[:,1:4], root_rot=clip[:,4:8],
                              dof=clip[:,8:], fps=fps)},dest/(name+'.pkl'))
        grounded = clip[:,1:4].copy()
        grounded[:,2] += fk['sdk3_ground_z_offset_m']
        grounded_name = name+'_sdk3_grounded'
        joblib.dump({grounded_name:dict(root_trans_offset=grounded, root_rot=clip[:,4:8],
                                       dof=clip[:,8:], fps=fps)},dest/(grounded_name+'.pkl'))
        middle = len(clip)//2
        standing = dict(
            source=str(path), source_frame=row['start_frame']+middle,
            root_pos=clip[middle,1:4].tolist(), root_quat_xyzw=clip[middle,4:8].tolist(),
            joint_names=SERIAL_JOINT_NAMES, joint_positions=clip[middle,8:].tolist())
        (dest/'standing_pose.json').write_text(json.dumps(standing,indent=2)+'\n')
        standing['root_pos'] = grounded[middle].tolist()
        standing['sdk3_ground_z_offset_m'] = fk['sdk3_ground_z_offset_m']
        (dest/'standing_pose_sdk3.json').write_text(json.dumps(standing,indent=2)+'\n')
        if renderer is not None:
            front, side = picture(clip[middle], 175), picture(clip[middle], 85)
            panel = Image.new('RGB',(960,525),'#fafafa')
            panel.paste(front,(0,45));panel.paste(side,(480,45))
            ImageDraw.Draw(panel).text((12,8), f"{rank}. {row['clip']}  frames {row['start_frame']}..{row['end_frame']}  {row['duration_s']:g}s\nFK {'PASS' if fk['passed'] else 'REVIEW'}   front / side", fill='#111111')
            panel.save(dest/'pose.png')
            panels.append(panel)
            # Raw source motion preview, not a dynamically simulated robot.
            frames = []
            for k in range(0,len(clip),max(1,round(fps/10))):
                frame = picture(clip[k], 140)
                ImageDraw.Draw(frame).text((10,10),f"{row['clip']} | source frame {row['start_frame']+k}",fill='#222222')
                frames.append(frame)
            frames[0].save(dest/'preview.gif',save_all=True,append_images=frames[1:],duration=100,loop=0)
        (dest/'metrics.json').write_text(json.dumps(row,indent=2)+'\n')
        print('FK',row['clip'],row['start_frame'],json.dumps(fk),flush=True)
    if renderer is not None:
        renderer.close()
        sheet = Image.new('RGB',(960,525*len(panels)),'white')
        for i,panel in enumerate(panels):
            sheet.paste(panel,(0,525*i))
        sheet.save(out/'contact_sheet.png')


def write_report(result, out):
    rows = result['candidates']
    valid = [r for r in rows if r['fk']['passed']]
    recommended = []
    for duration in (5.,2.):
        pool = [r for r in valid if r['duration_s']==duration]
        if pool:
            recommended.append(min(pool,key=lambda r:r['score']))
    other = [r for r in valid if r['clip'] not in {x['clip'] for x in recommended}]
    if other:
        recommended.append(min(other,key=lambda r:r['score']))
    result['recommended'] = [r['artifact_directory'] for r in recommended]
    cards = []
    for i,r in enumerate(recommended,1):
        folder = Path(r['artifact_directory']).relative_to(out.resolve()).as_posix()
        name = Path(folder).name
        e = html.escape
        cards.append(f'''<section><h2>{i}. {e(r['clip'])} — {r['duration_s']:g} 秒</h2>
<p>源帧 {r['start_frame']}–{r['end_frame']}（0 起算，含首尾）；{r['start_s']:.3f}–{r['end_s']:.3f} 秒。</p>
<p>根节点速度 P95：{r['root_speed_p95']:.4f} m/s；最大根倾角：{r['tilt_max']:.2f}°；
足部速度 P95：{r['fk']['foot_speed_p95']:.4f} m/s；首尾关节 RMS 差：{r['seam_joint_rms']:.4f} rad。</p>
<img src="{folder}/pose.png" alt="站立姿态正面与侧面">
<p><a href="{folder}/preview.gif">动作预览 GIF</a> · <a href="{folder}/{name}.csv">原片段 CSV</a> ·
<a href="{folder}/{name}.pkl">原片段 PKL</a> · <a href="{folder}/{name}_sdk3_grounded.pkl">SDK3 地面校正 PKL</a> ·
<a href="{folder}/standing_pose_sdk3.json">单帧站姿 JSON（源帧 {r['start_frame']+round(r['duration_s']*r['fps'])//2}）</a> ·
<a href="{folder}/metrics.json">指标</a></p></section>''')
    rejected = ', '.join(f"{r['clip']} / {r['start_frame']}–{r['end_frame']}" for r in rows if not r['fk']['passed'])
    offset_note = (f"首选片段的平移量为 {recommended[0]['fk']['sdk3_ground_z_offset_m']*1000:.1f} mm。"
                   if recommended else '本次没有满足条件的候选。')
    report = f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>LAFAN1 站立姿态筛选</title><style>body{{font:16px/1.7 system-ui,sans-serif;max-width:1050px;margin:40px auto;padding:0 20px;color:#182538;background:#f3f5f7}}
h1,h2{{line-height:1.35}}section{{background:white;padding:24px;margin:24px 0;border-radius:12px}}img{{width:100%;height:auto}}a{{color:#1761ad}}code{{overflow-wrap:anywhere}}</style>
<h1>LAFAN1 站立姿态候选</h1><p>扫描 {len(result['clips'])} 个天工重定向动作、{result['total_frames']:,} 帧（30 Hz）；
初筛 {result['total_candidate_windows']} 个重叠窗口，保留 {len(rows)} 个独立候选/时长变体，{len(valid)} 个通过姿态复核。
来源：<code>{html.escape(result['source'])}</code>，与当前 InstantTrack checkpoint 的数据版本一致。</p>
<p><strong>优先选 5 秒版本作为 IDLE 候选；更强调静止时可选 2 秒版本。</strong>两段来自同一次站立停顿，不是独立录制。</p>
{''.join(cards)}<section><h2>筛选口径与限制</h2><p>窗口长度 2/3/5 秒，步进约 0.267 秒；排除录制首尾 1 秒。
初筛阈值：根水平速度 P95 &lt;0.08 m/s、根角速度 P95 &lt;0.25 rad/s、腿部逐帧关节速度 RMS 的 P95 &lt;0.35 rad/s、
手臂同指标 &lt;0.65 rad/s、根倾角 &lt;12°、根高度 &gt;0.85 m、膝角 &lt;0.9 rad、手臂姿态评分 &lt;0.75 rad。</p>
<p>SDK3 模型运动学复核：足部速度 P95 &lt;0.08 m/s、两脚最低点高度差 &lt;4 cm、重心投影位于足部投影包络内（允许 1 cm 容差）、
上身倾角 &lt;20°、手腕不高于腰部基准 15 cm。这里的 FK PASS 表示姿态检查，不能替代接触/动力学稳定性验证。</p>
<p>原数据在 SDK3 模型上的足底可能低于地面。另附校正版，只统一平移根 z，使整段最低足底点距地面 5 mm；
原 CSV/PKL 和关节角保持不变，具体平移量见指标。{offset_note}</p>
<p>预览使用跟随视角：逐帧将根 xy/yaw 居中，展示姿态变化；实际平移/转向见指标和原数据。不是策略闭环录像。
尚未测试这些候选在 InstantTrack 中的闭环循环，未替换当前 IDLE 配置。</p>
<p>未通过复核：{html.escape(rejected or '无')}。</p><p><a href="screening.json">完整筛选结果 JSON</a></p></section></html>'''
    (out/'index.html').write_text(report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=ROOT.parent/'assets/data/lafan1/tiangong2dex_jointVel')
    parser.add_argument('--output', type=Path, default=ROOT/'output/lafan_standing')
    parser.add_argument('--render', action='store_true', help='Render front/side poses and raw-motion GIFs')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    all_rows, counts = [], []
    for path in sorted(args.source.glob('*.csv')):
        rows, frames, fps = candidates(path)
        all_rows.extend(rows)
        counts.append(dict(clip=path.stem, frames=frames, fps=fps, candidate_windows=len(rows)))
    if not counts:
        raise ValueError('No CSVs found')
    # Prefer 3/5-second windows; retain 2-second clips when longer standing is absent.
    selected = []
    for row in sorted(all_rows, key=lambda x:x['score'] + (1. if x['duration_s']==2. else 0.)):
        if any(r['clip']==row['clip'] and not (row['end_s']+1 < r['start_s'] or row['start_s'] > r['end_s']+1) for r in selected):
            continue
        selected.append(row)
        if len(selected) >= 60:
            break
    # Also retain the quietest alternatives at each duration, even if they overlap.
    for duration in (5.,2.,3.):
        pool = [r for r in all_rows if r['duration_s']==duration]
        if pool:
            best = min(pool,key=lambda r:r['score'])
            if best not in selected:
                selected.append(best)
    review_and_export(selected, args.output/'candidates', args.render)
    result = dict(source=str(args.source.resolve()), clips=counts, total_frames=sum(c['frames'] for c in counts),
                  total_candidate_windows=len(all_rows), candidates=selected,
                  stage='kinematic speed/posture screening; no dynamics test')
    write_report(result,args.output)
    (args.output/'screening.json').write_text(json.dumps(result,indent=2)+'\n')
    print(f'{len(counts)} clips / {result["total_frames"]} frames / {len(all_rows)} candidate windows')
    for row in selected[:20]:
        print(row['clip'], row['start_frame'], row['end_frame'], 's',row['duration_s'],
              'score',round(row['score'],3), 'v95',round(row['root_speed_p95'],4),
              'leg95',round(row['leg_speed_rms_p95'],3),'arms95',round(row['arm_speed_rms_p95'],3),
              'tilt',round(row['tilt_max'],2),'armsPose',round(row['arm_pose_rms'],3))


if __name__ == '__main__':
    main()

# 壓力測試結果

70 / 110 個場景；每個 90 s。標記：**C** 碰撞、**P** 永久停住、**N** 兩車 < 0.15 m 或離牆 < 0.05 m

| 場景 | 超車 | 開始超車 | 碰撞 | 最小兩車 m | 最小離牆 後/前 m | 後車最高 m/s | 最長停車 s | 放棄 / 註記 | 不信任 | 標記 | strategy.py mtime |
|---|---|---|---|---|---|---|---|---|---|---|---|
| grid_L0.2_E1.0 | 2 | 2 | - | 0.3 | 0.075/0.175 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.2_E1.4 | 2 | 2 | - | 0.276 | 0.075/0.175 | 1.2 | 0.0 | lane_blocked:predicted_wall_clearance×2 | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.2_E1.8 | 2 | 2 | - | 0.324 | 0.046/0.125 | 1.2 | 0.0 | lane_blocked:predicted_wall_clearance×2 | lead_off_line×2, lead_speed_unsteady×1 | N | 2026-12-10 23:20:49 |
| grid_L0.3_E1.0 | 1 | 2 | - | 0.301 | 0.075/0.155 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.3_E1.4 | 2 | 3 | - | 0.289 | 0.075/0.125 | 1.2 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.3_E1.8 | 2 | 3 | - | 0.266 | 0.075/0.175 | 1.4 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.4_E1.0 | 0 | 0 | - | 0.567 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.4_E1.4 | 3 | 4 | - | 0.268 | 0.075/0.155 | 1.4 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.4_E1.8 | 3 | 4 | - | 0.274 | 0.075/0.125 | 1.8 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.5_E1.0 | 0 | 0 | - | 0.554 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.5_E1.4 | 0 | 0 | - | 0.554 | 0.199/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.5_E1.8 | 0 | 0 | - | 0.565 | 0.181/0.133 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.6_E1.0 | 0 | 0 | - | 0.556 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.6_E1.4 | 0 | 0 | - | 0.531 | 0.175/0.155 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.6_E1.8 | 0 | 0 | - | 0.536 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.7_E1.0 | 0 | 0 | - | 0.553 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.7_E1.4 | 0 | 0 | - | 0.557 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| grid_L0.7_E1.8 | 0 | 0 | - | 0.557 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| seed2_s5_g1.2_L0.3_E1.0 | 2 | 2 | - | 0.247 | 0.075/0.155 | 1.0 | 0.0 | - | lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| seed3_s7.5_g2.5_L0.3_E1.0 | 2 | 2 | - | 0.287 | 0.116/0.155 | 1.0 | 0.0 | - | lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| seed4_s0.5_g1.6_L0.3_E1.0 | 1 | 1 | - | 0.265 | 0.125/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| locnoise_lead_L0.3_E1.0 | 0 | 1 | - | 0.446 | 0.125/0.125 | 1.0 | 0.0 | unreliable:lead_off_line×1 | lead_off_line×6, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| locnoise_ego_L0.3_E1.0 | 1 | 3 | - | 0.188 | 0.025/0.155 | 1.0 | 0.85 | lane_blocked:predicted_wall_clearance×5, recover×4, lane_blocked:predicted_pair_clearance×1 | lead_off_line×2, lead_speed_unsteady×1 | N | 2026-12-10 23:20:49 |
| locbias_lead_L0.3_E1.0 | 2 | 2 | - | 0.359 | 0.116/0.075 | 1.0 | 0.0 | - | lead_off_line×3, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| locbias_ego_L0.3_E1.0 | 0 | 0 | - | 0.513 | 0.116/0.175 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| slowservo_ego_L0.3_E1.0 | 1 | 1 | - | 0.285 | 0.025/0.175 | 1.0 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:20:49 |
| slowmotor_ego_L0.3_E1.0 | 1 | 2 | - | 0.254 | 0.125/0.175 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:20:49 |
| egofast8_L0.3_E1.0 | 2 | 2 | - | 0.279 | 0.075/0.175 | 1.08 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:24:59 |
| egoslow8_L0.3_E1.0 | 1 | 2 | - | 0.327 | 0.075/0.125 | 0.93 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:24:59 |
| leadfast10_L0.3_E1.0 | 3 | 3 | - | 0.263 | 0.075/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:24:59 |
| leadslow10_L0.3_E1.0 | 2 | 2 | - | 0.273 | 0.075/0.125 | 1.0 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:24:59 |
| leadspeedup_inpass_L0.3_E1.0 | 0 | 1 | - | 0.27 | 0.075/0.125 | 1.0 | 0.15 | lane_blocked:predicted_pair_clearance×1, pass_window_missed×1 | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:24:59 |
| leadslowdown_inpass_L0.3_E1.0 | 1 | 1 | - | 0.323 | 0.075/0.175 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:24:59 |
| leadspeedup_t30_L0.3_E1.0 | 1 | 1 | - | 0.275 | 0.125/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:24:59 |
| radioloss25_L0.3_E1.0 | 2 | 2 | - | 0.264 | 0.075/0.133 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:24:59 |
| outage2.5_inpass_L0.3_E1.0 | 0 | 2 | - | 0.425 | 0.075/0.125 | 1.0 | 2.05 | recover×2 | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:24:59 |
| outage3_alongside_L0.3_E1.0 | 1 | 1 | - | 0.283 | 0.087/0.125 | 1.0 | 2.45 | - | lead_off_line×2, lead_speed_unsteady×2 | - | 2026-12-10 23:24:59 |
| leadstop_approach_L0.3_E1.0 | 2 | 2 | - | 0.303 | 0.075/0.175 | 1.0 | 6.15 | - | lead_off_line×1, lead_speed_unsteady×3 | - | 2026-12-10 23:24:59 |
| leadstop_alongside_L0.3_E1.0 | 2 | 2 | - | 0.294 | 0.075/0.175 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×3 | - | 2026-12-10 23:24:59 |
| leadstop_perm_inpass_L0.3_E1.0 | 1 | 1 | - | 0.245 | 0.116/0.175 | 1.0 | 31.5 (永久) | - | lead_off_line×1, lead_speed_unsteady×2 | P | 2026-12-10 23:24:59 |
| leadstuck_alongside_L0.3_E1.0 | 1 | 2 | - | 0.331 | 0.025/0.175 | 1.0 | 51.25 (永久) | recover×1 | lead_off_line×1, lead_speed_unsteady×3, lead_pose_jump×2 | PN | 2026-12-10 23:24:59 |
| seed2_s5_g1.2_L0.4_E1.4 | 3 | 3 | - | 0.271 | 0.075/0.125 | 1.4 | 0.0 | - | lead_speed_unsteady×1 | - | 2026-12-10 23:24:59 |
| seed3_s7.5_g2.5_L0.4_E1.4 | 4 | 4 | - | 0.282 | 0.046/0.125 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×2 | lead_speed_unsteady×1, lead_off_line×2 | N | 2026-12-10 23:24:59 |
| seed4_s0.5_g1.6_L0.4_E1.4 | 3 | 3 | - | 0.28 | 0.046/0.155 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:24:59 |
| locnoise_lead_L0.4_E1.4 | 2 | 2 | - | 0.285 | 0.075/0.025 | 1.4 | 0.0 | - | lead_off_line×5, lead_speed_unsteady×1 | N | 2026-12-10 23:24:59 |
| locnoise_ego_L0.4_E1.4 | 2 | 4 | - | 0.218 | 0.025/0.175 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×5, recover×3 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:24:59 |
| locbias_lead_L0.4_E1.4 | 4 | 4 | - | 0.343 | 0.075/0.075 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×2 | lead_off_line×3, lead_speed_unsteady×1 | - | 2026-12-10 23:24:59 |
| locbias_ego_L0.4_E1.4 | 2 | 3 | - | 0.194 | 0.075/0.125 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:24:59 |
| slowservo_ego_L0.4_E1.4 | 1 | 4 | - | 0.205 | 0.025/0.175 | 1.4 | 43.25 | lane_blocked:predicted_wall_clearance×5, recover×1 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:24:59 |
| slowmotor_ego_L0.4_E1.4 | 3 | 4 | - | 0.263 | 0.075/0.133 | 1.4 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:24:59 |
| egofast8_L0.4_E1.4 | 3 | 4 | - | 0.263 | 0.075/0.125 | 1.51 | 0.0 | lane_blocked:predicted_wall_clearance×2 | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:24:59 |
| egoslow8_L0.4_E1.4 | 3 | 4 | - | 0.234 | 0.075/0.125 | 1.3 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:24:59 |
| leadfast10_L0.4_E1.4 | 4 | 4 | - | 0.235 | 0.087/0.175 | 1.4 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:28:44 |
| leadslow10_L0.4_E1.4 | 2 | 2 | - | 0.297 | 0.075/0.155 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:28:44 |
| leadspeedup_inpass_L0.4_E1.4 | 0 | 1 | - | 0.264 | 0.087/0.155 | 1.4 | 0.65 | lane_blocked:predicted_pair_clearance×1, unreliable:lead_speed_unsteady×1 | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:28:44 |
| leadslowdown_inpass_L0.4_E1.4 | 2 | 2 | - | 0.275 | 0.075/0.175 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×2, lead_speed_unsteady×2 | - | 2026-12-10 23:28:44 |
| leadspeedup_t30_L0.4_E1.4 | 1 | 1 | - | 0.302 | 0.125/0.125 | 1.4 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:28:44 |
| radioloss25_L0.4_E1.4 | 3 | 3 | - | 0.262 | 0.075/0.133 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:28:44 |
| outage2.5_inpass_L0.4_E1.4 | 3 | 4 | - | 0.281 | 0.075/0.125 | 1.4 | 1.85 | recover×1 | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:28:44 |
| outage3_alongside_L0.4_E1.4 | 2 | 2 | - | 0.288 | 0.087/0.125 | 1.4 | 2.35 | - | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:28:44 |
| leadstop_approach_L0.4_E1.4 | 3 | 3 | - | 0.293 | 0.075/0.125 | 1.4 | 6.15 | - | lead_off_line×1, lead_speed_unsteady×3 | - | 2026-12-10 23:28:44 |
| leadstop_alongside_L0.4_E1.4 | 2 | 2 | - | 0.264 | 0.075/0.125 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×3 | - | 2026-12-10 23:28:44 |
| leadstop_perm_inpass_L0.4_E1.4 | 7 | 7 | - | 0.301 | 0.075/0.175 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:28:44 |
| leadstuck_alongside_L0.4_E1.4 | 1 | 1 | - | 0.229 | 0.075/0.175 | 1.4 | 23.2 (永久) | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×3, lead_pose_jump×2 | P | 2026-12-10 23:28:44 |
| seed2_s5_g1.2_L0.5_E1.8 | 0 | 0 | - | 0.567 | 0.175/0.125 | 1.0 | 0.0 | - | lead_speed_unsteady×1, lead_off_line×1 | - | 2026-12-10 23:28:44 |
| seed3_s7.5_g2.5_L0.5_E1.8 | 0 | 0 | - | 0.552 | 0.199/0.125 | 1.0 | 0.0 | - | lead_speed_unsteady×1 | - | 2026-12-10 23:28:44 |
| seed4_s0.5_g1.6_L0.5_E1.8 | 0 | 0 | - | 0.55 | 0.199/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:28:44 |
| locnoise_lead_L0.5_E1.8 | 0 | 3 | - | 0.284 | 0.181/0.075 | 1.22 | 0.0 | pass_window_missed×3 | lead_off_line×6, lead_speed_unsteady×1 | - | 2026-12-10 23:28:44 |
| locnoise_ego_L0.5_E1.8 | 0 | 0 | - | 0.511 | 0.133/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:28:44 |
| locbias_lead_L0.5_E1.8 | 0 | 0 | - | 0.528 | 0.175/0.075 | 1.0 | 0.0 | - | lead_off_line×4, lead_speed_unsteady×1 | - | 2026-12-10 23:28:44 |

## 事件

- grid_L0.2_E1.8 t=85.8~85.8 ['ego_wall'] min_pair=0.425 ego={'s': 9.57, 'd': 0.313, 'v': 1.2, 'steer': -0.256, 'wall': 0.046} lead={'s': 0.34, 'd': -0.264, 'v': 0.2, 'steer': 0.019, 'wall': 0.175}
- locnoise_ego_L0.3_E1.0 t=27.3~27.35 ['ego_wall'] min_pair=0.455 ego={'s': 9.26, 'd': 0.291, 'v': 1.0, 'steer': -0.264, 'wall': 0.025} lead={'s': 0.18, 'd': -0.233, 'v': 0.3, 'steer': -0.005, 'wall': 0.175}
- slowservo_ego_L0.3_E1.0 t=58.25~58.5 ['ego_wall'] min_pair=0.406 ego={'s': 9.57, 'd': 0.313, 'v': 1.0, 'steer': -0.2, 'wall': 0.046} lead={'s': 0.38, 'd': -0.264, 'v': 0.3, 'steer': 0.003, 'wall': 0.175}
- leadstuck_alongside_L0.3_E1.0 t=38.35~90.0 ['ego_wall'] min_pair=0.616 ego={'s': 9.85, 'd': 0.322, 'v': 0.83, 'steer': -0.307, 'wall': 0.046} lead={'s': 0.94, 'd': -0.295, 'v': 0.0, 'steer': -0.0, 'wall': 0.225}
- seed3_s7.5_g2.5_L0.4_E1.4 t=8.75~8.9 ['ego_wall'] min_pair=0.473 ego={'s': 9.36, 'd': 0.278, 'v': 1.4, 'steer': -0.236, 'wall': 0.046} lead={'s': 0.35, 'd': -0.288, 'v': 0.4, 'steer': 0.032, 'wall': 0.175}
- seed4_s0.5_g1.6_L0.4_E1.4 t=24.95~24.95 ['ego_wall'] min_pair=0.492 ego={'s': 9.56, 'd': 0.315, 'v': 1.22, 'steer': -0.306, 'wall': 0.046} lead={'s': 0.46, 'd': -0.284, 'v': 0.4, 'steer': -0.006, 'wall': 0.175}
- locnoise_lead_L0.4_E1.4 t=44.4~45.5 ['lead_wall'] min_pair=0.476 ego={'s': 9.02, 'd': 0.07, 'v': 1.08, 'steer': -0.027, 'wall': 0.225} lead={'s': 0.28, 'd': -0.373, 'v': 0.4, 'steer': -0.102, 'wall': 0.046}
- locnoise_ego_L0.4_E1.4 t=21.4~21.7 ['ego_wall'] min_pair=0.39 ego={'s': 9.26, 'd': 0.296, 'v': 1.4, 'steer': -0.26, 'wall': 0.025} lead={'s': 0.22, 'd': -0.239, 'v': 0.4, 'steer': 0.038, 'wall': 0.175}
- locnoise_ego_L0.4_E1.4 t=44.85~45.55 ['ego_wall'] min_pair=0.422 ego={'s': 9.53, 'd': 0.3, 'v': 1.4, 'steer': -0.069, 'wall': 0.025} lead={'s': 0.42, 'd': -0.247, 'v': 0.4, 'steer': -0.014, 'wall': 0.175}
- slowservo_ego_L0.4_E1.4 t=21.55~22.05 ['ego_wall'] min_pair=0.416 ego={'s': 9.53, 'd': 0.326, 'v': 1.4, 'steer': -0.128, 'wall': 0.025} lead={'s': 0.29, 'd': -0.252, 'v': 0.4, 'steer': 0.009, 'wall': 0.175}
- slowservo_ego_L0.4_E1.4 t=26.45~26.65 ['ego_wall'] min_pair=0.906 ego={'s': 4.04, 'd': 0.318, 'v': 1.0, 'steer': -0.312, 'wall': 0.025} lead={'s': 2.55, 'd': -0.117, 'v': 0.4, 'steer': -0.42, 'wall': 0.781}
- slowservo_ego_L0.4_E1.4 t=44.4~90.0 ['ego_wall'] min_pair=0.205 ego={'s': 9.53, 'd': 0.318, 'v': 1.4, 'steer': -0.125, 'wall': 0.025} lead={'s': 0.37, 'd': -0.272, 'v': 0.4, 'steer': 0.01, 'wall': 0.175}

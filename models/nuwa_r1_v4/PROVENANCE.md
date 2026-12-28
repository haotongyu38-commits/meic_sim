# Nuwa-R1-V4 模型来源

- 用户提供：`女娲补天-R1-V4.zip`，sha256 `17500177f2789634636a4fe5cb9b904153aead983861a95d67396bf175d436ee`
- 使用文件：`Nuwa-R1/src/vehicle.js`，sha256 `9991154e2a20fdc2d4965c872b34272ddb1872ca5ff54b1f1b418de69bc5f158`
- 本目录 `vehicle.js` 为该文件的副本（只用于派生结构参数）。
- 派生出的 URDF：`robots/br_nuwa_v4.urdf`
- 来源状态：`illustrative_from_vehicle_js`（不是实车认证 URDF；zip README 说明上装/BR 动作是示意，TR 的 420mm/54mm 来自 app_chassis_data.c）。

## 提取的模型参数

```json
{
  "offset_m": 0.21,
  "wheel_radius_m": 0.054,
  "deck_height_m": 0.204,
  "br_crest_m": 0.634,
  "wheel_width_m": 0.057,
  "base_length_m": 0.606,
  "base_width_m": 0.588,
  "base_height_m": 0.083,
  "base_link_height_m": 0.121,
  "lift_min_m": 0.245,
  "lift_max_m": 1.06,
  "reach_min_m": 0.065,
  "reach_max_m": 0.586,
  "jaw_span_min_m": 0.1,
  "jaw_span_max_m": 0.175,
  "jaw_span_initial_m": 0.183,
  "grip_radius_block_m": 0.175,
  "grip_radius_cap_m": 0.1,
  "grip_radius_ball_m": 0.105,
  "br_cargo_slots": 2,
  "steer_axes": 4,
  "wheel_axes": 4,
  "provenance": {
    "zip_sha256_expected": "17500177f2789634636a4fe5cb9b904153aead983861a95d67396bf175d436ee",
    "vehicle_js_sha256": "9991154e2a20fdc2d4965c872b34272ddb1872ca5ff54b1f1b418de69bc5f158",
    "vehicle_js_sha256_expected": "9991154e2a20fdc2d4965c872b34272ddb1872ca5ff54b1f1b418de69bc5f158",
    "source_status": "illustrative_from_vehicle_js",
    "note": "README: 原型 TR 四舵轮 420 mm 间距/54 mm 轮半径参考 app_chassis_data.c；上装、BR 与动作时长为示意；不是实测 CAD。"
  },
  "assumptions": {
    "masses_kg": {
      "base": 26.0,
      "wheel_each": 1.0,
      "steer_each": 0.5,
      "lift": 2.0,
      "reach": 1.0,
      "jaw_each": 0.4,
      "tcp": 0.2,
      "total": 36.0
    },
    "note": "zip 不含质量/惯量；质量分配为仿真示意值，惯量由盒/圆柱公式估算，不得当实车参数。"
  },
  "retrofit": {
    "source_status": "provisional_user_requested_additions",
    "wrist": {
      "axis": [
        1,
        0,
        0
      ],
      "limit_rad": 3.141592653589793,
      "mass_kg": 0.15
    },
    "center_wheels": {
      "x_m": 0.0,
      "y_m": [
        0.17,
        -0.17
      ],
      "retracted_z_m": 0.22,
      "stroke_m": 0.7,
      "radius_m": 0.1,
      "width_m": 0.057,
      "slide_effort_n": 500.0,
      "wheel_effort_nm": 20.0,
      "carriage_mass_kg": 0.25,
      "wheel_mass_kg": 0.55
    }
  }
}
```

## 未从 zip 得到的内容

- 无实车 URDF/Xacro/mesh；本 URDF 用 box/cylinder 几何按 vehicle.js 的毫米尺寸重建。
- zip 未给质量、惯量、摩擦、制动、夹持力、升降行程/力矩；URDF 中质量与惯量为估算，并在 `derived_model.json.assumptions` 标记。
- 没有 D455/MID360 安装外参；URDF 暂不伪造传感器位姿。
- 没有 app_chassis_data.c（README 引用了它，但不在 zip 里）。

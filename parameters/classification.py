"""Parameter generality & calibration-tier metadata across same-model units.

Classifies every parameter in the unified pure-mechanistic eRob digital twin into
four actionable engineering tiers:
- `spec_or_readback`      : Deterministic from catalog spec or drive register readback (no fitting).
- `same_model_transferable`: Small inter-unit variance within the same model & gear ratio; usable directly as prior.
- `unit_specific_noload`  : Large inter-unit variance (e.g., random assembly phase or seal/grease preload),
                            identifiable under single-unit no-load calibration.
- `unit_specific_loaded`  : Unit- or mounting-specific under medium/high torque; retain same-model prior for
                            general use and calibrate under load for sub-0.15 mm high-precision tasks.
"""

from __future__ import annotations

from typing import Any

CALIBRATION_TIERS: dict[str, dict[str, str]] = {
    "spec_or_readback": {
        "label_zh": "规格真值 / 板端直读（免标定）",
        "transferable": "精确确定",
        "action_zh": "按型号速比查表，并从驱动器直接读取伺服与滤波器寄存器，无需辨识。",
    },
    "same_model_transferable": {
        "label_zh": "同型号大致通用（可跨台复用初值）",
        "transferable": "大致通用",
        "action_zh": "主要由电磁设计、转子几何、柔轮壁厚或润滑脂牌号决定，同型号同速比可直接复用标准值作初值。",
    },
    "unit_specific_noload": {
        "label_zh": "单机特异 · 需空载标定",
        "transferable": "不可通用（个体差异大）",
        "action_zh": "受装配零位相位、油封/轴承预紧或注脂量影响，跨台借用误差大，需单模组空载标定。",
    },
    "unit_specific_loaded": {
        "label_zh": "单机/装机特异 · 带载需标定（高精度整臂标定）",
        "transferable": "初值可通用，精调需带载",
        "action_zh": "空载下不可观测（not_identified）；一般场景沿用同型号通用初值，高动态/亚毫米轨迹任务需在带载工况下标定。",
    },
    "candidate_unit_specific": {
        "label_zh": "候选参数 · 单机独立温度修正（暂不强制同型号共用）",
        "transferable": "单机独立候选（candidate）",
        "action_zh": "默认 enable=false 不改变正式冷态基线；按需开启时由单机标定参考温度 t_ref_C 与黏温指数 gamma_eta_per_K 同步缩放输入端与输出端流变阻尼。",
    },
}

STIFFNESS_STRATIFICATION: list[dict[str, str]] = [
    {
        "layer": "1. 结构刚度与输出法兰倾覆刚度",
        "fields": "structural (flange_110_scale, flange_70_scale, link2_scale, link3_scale), output_flange_tilt_stiffness_Nm_rad",
        "generality": "高度通用",
        "dispersion": "由金属弹性模量与轴承/连杆 CAD 几何决定（110T V4 倾覆刚度 180 kN·m/rad，70T V4 为 86 kN·m/rad，整臂倍率均为 1.0）。",
        "calibration_advice": "直接采用型号规格与连杆截面刚度，无需逐台标定。",
    },
    {
        "layer": "2. 谐波传动中高扭矩主刚度（K2 / K3 段，>15%~20% 额定扭矩）",
        "fields": "trans.spring.k2_positive/negative, k3_positive/negative, k_high_pos_scale, k_high_neg_scale, speed_gain",
        "generality": "同型号大致通用",
        "dispersion": "跨过初始啮合区后多齿完全贴合，刚度主要由柔轮筒体壁厚决定，同型号实测离散度约 CV 5%~15%。",
        "calibration_advice": "无带载条件时直接复用同型号标准分段刚度曲线；高精度带载任务可精修高低段倍率。",
    },
    {
        "layer": "3. 低扭矩起始啮合刚度（K1 段）、正反向刚度非对称比与拐点 h1",
        "fields": "trans.spring.k1_positive/negative, k_pos_scale, k_neg_scale, h1_scale",
        "generality": "中等偏强个体特异（小尺寸模组更明显）",
        "dispersion": "微幅低载区受波发生器椭圆过盈公差与偏心影响：大尺寸 110T 同型号极差约 10%~12%（但正反向自身相差约 25%~30%）；小尺寸 70T 受微米级装配公差影响，个体及正反向间可相差 1.5~3 倍。",
        "calibration_advice": "一般应用可用同型号均值；高精度定位/轨迹跟踪建议带载正反向标定。",
    },
    {
        "layer": "4. 啮合刚度角度调制相位与装机耦合动态柔度",
        "fields": "stiffness_mod_depth, stiffness_phase_rad, transmission_relaxation, harmonic_mechanics.compliance_modes",
        "generality": "强个体 / 强装机特异",
        "dispersion": "调制相位随装配零位在 [-π, π] 随机分布；内部动态柔度（7~26 Hz）与松弛支路同机械臂安装底座、悬臂连杆耦合相关。",
        "calibration_advice": "未标定时调制深度与扩展动态柔度显式置零；装机后通过多姿态动态闭环录波标定。",
    },
]

PARAMETER_CLASSIFICATION: dict[str, dict[str, Any]] = {
    # --- Tier 0: Spec or Board Readback ---
    "model_id": {
        "tier": "spec_or_readback",
        "category": "规格与电气基础",
        "summary_zh": "模组型号与标称速比标识（如 erob110_120、erob70_100）。",
    },
    "phys.N_Nkin_Vdc_R_L_pole_pairs": {
        "tier": "spec_or_readback",
        "category": "规格与电气基础",
        "summary_zh": "标称速比 N、运动学速比 Nkin=N+1、母线电压 Vdc、相电阻 R、等效电感 L、极对数 pole_pairs。",
    },
    "enc_and_encoder_filter": {
        "tier": "spec_or_readback",
        "category": "规格与传感链路",
        "summary_zh": "双端编码器位数（17/19 bit）及 iC-MU 磁编硬件滤波档位 FILT 与磁周期数 MPC。",
    },
    "csp_servo": {
        "tier": "spec_or_readback",
        "category": "板端伺服配置",
        "summary_zh": "驱动板位置/速度/电流环增益、速度前馈及二阶滤波器 Q16 系数，直接从模组寄存器读回。",
    },
    "structural": {
        "tier": "spec_or_readback",
        "category": "整臂结构刚度",
        "summary_zh": "输出法兰倾覆刚度（110T 180 kN·m/rad，70T 86 kN·m/rad）与 CAD 连杆截面刚度倍率，同结构高度通用。",
    },
    # --- Tier 1: Same-Model Roughly Transferable ---
    "current_to_torque_gain_scale": {
        "tier": "same_model_transferable",
        "category": "电磁转矩系数",
        "dispersion_zh": "110T 同型号极差 <2.5%（0.80~0.82）；70T 约 0.81~0.96",
        "summary_zh": "有效电磁转矩常数 Kt 倍率。同型号一致性好，且作为空载辨识的绝对力矩尺度基准；带载重力试验可进一步精修。",
    },
    "input_grease_knee_rad_s": {
        "tier": "same_model_transferable",
        "category": "双端摩擦与润滑脂流变（高速输入端 + 低速输出端）",
        "dispersion_zh": "110T 35~41 rad/s；70T 64~67 rad/s（极差 <3%~15%）",
        "summary_zh": "高速输入端（波发生器轴承与内壁）润滑脂剪切稀化拐点角速度，主要由油脂牌号与速比决定，同型号通用性强。",
    },
    "output_grease_knee_rad_s": {
        "tier": "same_model_transferable",
        "category": "双端摩擦与润滑脂流变（高速输入端 + 低速输出端）",
        "dispersion_zh": "110T 0.29~0.34 rad/s；70T 0.64~0.66 rad/s",
        "summary_zh": "低速输出端（交叉滚子输出轴承与刚柔轮啮合腔）润滑脂剪切稀化拐点角速度，同型号高度通用。",
    },
    "input_viscous_scale": {
        "tier": "same_model_transferable",
        "category": "双端摩擦与润滑脂流变（高速输入端 + 低速输出端）",
        "dispersion_zh": "110T 0.83~1.21；70T 0.70~1.25",
        "summary_zh": "高速输入端基础油渐近黏性阻尼 Bm 倍率（作用于电机/波发生器轴 ω_m），同型号可作良好初值，空载多速阶梯可单机精修。",
    },
    "k_high_pos_scale": {
        "tier": "same_model_transferable",
        "category": "传动扭转刚度（中高扭矩主段）",
        "dispersion_zh": "同型号主刚度 K2/K3 离散约 CV 5%~15%",
        "summary_zh": "正向中高扭矩段（>h1）分段刚度倍率，柔轮多齿完全啮合后同型号通用性较好；高精度带载工况可微调。",
    },
    "k_high_neg_scale": {
        "tier": "same_model_transferable",
        "category": "传动扭转刚度（中高扭矩主段）",
        "dispersion_zh": "同型号负向高载刚度离散约 CV 6%~18%",
        "summary_zh": "负向中高扭矩段（>h1）分段刚度倍率，同型号可初步通用；大负载折返工况可微调。",
    },
    "hms_multi_r_arcsec": {
        "tier": "same_model_transferable",
        "category": "预滑移滞回",
        "dispersion_zh": "统一固定尺度 [4, 18, 80, 320] arcsec",
        "summary_zh": "多支路 Maxwell-slip 滞回屈服转角网格，跨型号固定共用，仅各支路容量权重随个体标定。",
    },
    "load_presliding_travel_rad": {
        "tier": "same_model_transferable",
        "category": "预滑移滞回",
        "dispersion_zh": "统一固定 0.0005 rad",
        "summary_zh": "输出端 Dahl 预滑移特征转角尺度，同系列通用。",
    },
    # --- Tier 2: Unit-Specific, Identifiable Under No-Load ---
    "rest_error_phase_rad": {
        "tier": "unit_specific_noload",
        "category": "波发生器运动学啮合误差",
        "dispersion_zh": "[-π, π] 均匀随机分布（完全不可通用）",
        "summary_zh": "波发生器二倍频（O2）运动学传递误差相位，取决于单台装配零位；借用同型号其他轴相位可令纹波翻倍，需单台空载慢速恒速标定。",
    },
    "rest_error_amp_rad": {
        "tier": "unit_specific_noload",
        "category": "波发生器运动学啮合误差",
        "dispersion_zh": "30~111 μrad（同型号相差 2~3.7 倍）",
        "summary_zh": "波发生器二倍频（O2）运动学传递误差幅值，受零件偏心与椭圆度公差影响，空载慢速恒速段信噪比最高。",
    },
    "rest_error_o4_sin_rad": {
        "tier": "unit_specific_noload",
        "category": "波发生器运动学啮合误差",
        "dispersion_zh": "约 -5~+9 μrad，相位随装机零位随机",
        "summary_zh": "波发生器四倍频（O4）传递误差正弦分量，空载慢速段与 O2 同步锁相辨识；未标定时置 0。",
    },
    "rest_error_o4_cos_rad": {
        "tier": "unit_specific_noload",
        "category": "波发生器运动学啮合误差",
        "dispersion_zh": "约 -5~+9 μrad，相位随装机零位随机",
        "summary_zh": "波发生器四倍频（O4）传递误差余弦分量，空载慢速段与 O2 同步锁相辨识；未标定时置 0。",
    },
    "friction_m_scale": {
        "tier": "unit_specific_noload",
        "category": "双端低速库仑摩擦与油脂触变幅值",
        "dispersion_zh": "0.19~0.70（同型号相差达 3.6 倍）",
        "summary_zh": "高速输入端（电机与波发生器轴承）固态库仑干摩擦倍率，受油封与轴承预紧力影响显著，需空载多速阶梯标定。",
    },
    "friction_l_scale": {
        "tier": "unit_specific_noload",
        "category": "双端低速库仑摩擦与油脂触变幅值",
        "dispersion_zh": "0.01~0.41",
        "summary_zh": "低速输出端（交叉滚子轴承与输出油封）固态库仑干摩擦倍率，与输出端流变阻尼共同作用于 ω_l。",
    },
    "input_grease_thixotropic_Nm": {
        "tier": "unit_specific_noload",
        "category": "双端低速库仑摩擦与油脂触变幅值",
        "dispersion_zh": "110T 0.098~0.144 N·m；70T 0.013~0.051 N·m（输入轴原生单位）",
        "summary_zh": "高速输入端波发生器侧润滑脂低速触变剪切阻力（N·m，作用于 ω_m），占总折算流变损耗主项，受单台注脂量与磨合影响需空载标定。",
    },
    "output_grease_thixotropic_Nm": {
        "tier": "unit_specific_noload",
        "category": "双端低速库仑摩擦与油脂触变幅值",
        "dispersion_zh": "110T 0.43~0.63 N·m；70T 0.05~0.19 N·m（输出轴原生单位）",
        "summary_zh": "低速输出端交叉滚子轴承与刚柔轮啮合腔润滑脂触变阻力（N·m，作用于 ω_l），决定空载随速柔轮扭转与过零齿隙阻尼。",
    },
    "output_viscous_Nms_per_rad": {
        "tier": "unit_specific_noload",
        "category": "双端低速库仑摩擦与油脂触变幅值",
        "dispersion_zh": "110T 0.66~0.96 N·m·s/rad；70T 0.08~0.14 N·m·s/rad",
        "summary_zh": "低速输出端交叉滚子轴承与啮合腔基础油黏性阻尼 Bl（N·m·s/rad，作用于 ω_l），可由空载双编码器随速/随温扭转差锚定。",
    },
    "rotor_inertia_scale": {
        "tier": "unit_specific_noload",
        "category": "转子惯量",
        "dispersion_zh": "110T 1.06~1.11（<2%）；70T 1.01~1.22",
        "summary_zh": "转子轴向惯量 Jm 倍率。同型号初值已很接近；空载高角加速度激励下 Jm*Nkin^2 占总惯量 >95%，可精确锁定 Jm/Kt。",
    },
    "current_sampling_sincos_A": {
        "tier": "unit_specific_noload",
        "category": "电流采样偏置",
        "dispersion_zh": "0~0.04 A，电角度相位随机",
        "summary_zh": "电角度一阶电流采样偏置正余弦分量，空载慢速段按极对数锁相检测；未标定时置 [0, 0]。",
    },
    "backlash_arcsec": {
        "tier": "unit_specific_noload",
        "category": "齿隙与微幅换向",
        "dispersion_zh": "2.8~10.2 arcsec（默认通用初值 5 arcsec）",
        "summary_zh": "输出端等效总齿隙，出厂默认 5 角秒可初步通用；微幅过零往返与带载换向可单台精修。",
    },
    "load_presliding_Nm": {
        "tier": "unit_specific_noload",
        "category": "齿隙与微幅换向",
        "dispersion_zh": "0.025~0.54 N·m",
        "summary_zh": "微幅换向输出侧 Dahl 预滑移容量，可在空载微幅往返与带载驻留段辨识。",
    },
    # --- Tier 3: Unit/Mounting-Specific, Requires Loaded Calibration ---
    "k_pos_scale": {
        "tier": "unit_specific_loaded",
        "category": "传动扭转刚度（低载起始段与正反非对称）",
        "dispersion_zh": "110T 1.04~1.15（较稳）；70T 0.55~1.77（受微米级过盈公差影响大）",
        "summary_zh": "正向起始分段刚度倍率。空载传递力矩极小不可观测，默认取 1.0；高精度带载定位建议实测标定。",
    },
    "k_neg_scale": {
        "tier": "unit_specific_loaded",
        "category": "传动扭转刚度（低载起始段与正反非对称）",
        "dispersion_zh": "110T 1.32~1.50；70T 1.06~1.89（正反向存在明显非对称）",
        "summary_zh": "负向起始分段刚度倍率。受波发生器椭圆装配偏心影响正反向非对称显著，高精度带载工况需正反向分别标定。",
    },
    "h1_scale": {
        "tier": "unit_specific_loaded",
        "category": "传动扭转刚度（低载起始段与正反非对称）",
        "dispersion_zh": "110T 1.27~1.42；70T 0.74~1.41",
        "summary_zh": "第一分段刚度拐点 h1 倍率，决定软啮合区向主刚度区过渡转角，需中大扭矩激励标定。",
    },
    "rest_error_abs_sin_rad_per_Nm": {
        "tier": "unit_specific_loaded",
        "category": "受载谐波漂移与刚度调制",
        "dispersion_zh": "随单台受载齿侧接触分布变化，相位特异",
        "summary_zh": "随传递扭矩幅值变化的 O2 谐波正弦漂移率，仅在带载下可观测；未标定时置 0。",
    },
    "rest_error_abs_cos_rad_per_Nm": {
        "tier": "unit_specific_loaded",
        "category": "受载谐波漂移与刚度调制",
        "dispersion_zh": "随单台受载齿侧接触分布变化，相位特异",
        "summary_zh": "随传递扭矩幅值变化的 O2 谐波余弦漂移率，仅在带载下可观测；未标定时置 0。",
    },
    "stiffness_mod_depth": {
        "tier": "unit_specific_loaded",
        "category": "受载谐波漂移与刚度调制",
        "dispersion_zh": "0.03~0.11",
        "summary_zh": "啮合刚度随波发生器二倍频周期调制的深度，需带载运动激励；未标定时置 0。",
    },
    "stiffness_phase_rad": {
        "tier": "unit_specific_loaded",
        "category": "受载谐波漂移与刚度调制",
        "dispersion_zh": "[-π, π] 随机分布（强个体特异）",
        "summary_zh": "啮合刚度周期调制相位，不可跨台借用；未标定时置 0。",
    },
    "hms_multi_W_Nm": {
        "tier": "unit_specific_loaded",
        "category": "多尺度滞回与黏弹松弛",
        "dispersion_zh": "中大尺度支路随受载齿面摩擦分布变化",
        "summary_zh": "四支路 Prandtl-Ishlinskii HMS 滞回扭矩容量；同型号均值可作初值，精细轨迹跟踪需带载换向标定。",
    },
    "transmission_relaxation": {
        "tier": "unit_specific_loaded",
        "category": "多尺度滞回与黏弹松弛",
        "dispersion_zh": "松弛时间常数较稳，刚度权重随装机状态变化",
        "summary_zh": "主黏弹性应力松弛支路（tau_s, stiffness_Nm_per_rad），刻画急刹驻留蠕变，需带载急停停留工况标定。",
    },
    "mesh_damping_Nm_s_per_rad": {
        "tier": "unit_specific_loaded",
        "category": "高频啮合阻尼",
        "dispersion_zh": "0~100 N·m·s/rad",
        "summary_zh": "齿面受载接触高频阻尼，同型号均值可作初值，高动态加减速工况可精修。",
    },
    "bulk_damping_Nm_s_per_rad": {
        "tier": "unit_specific_loaded",
        "category": "高频啮合阻尼",
        "dispersion_zh": "110T 16~40；70T 3.9~5.6 N·m·s/rad",
        "summary_zh": "柔轮体阻尼，同型号量级一致（可初步通用），高动态急停振铃工况可精修。",
    },
    "harmonic_mechanics": {
        "tier": "unit_specific_loaded",
        "category": "扩展谐波本构（松弛 / 内部动态柔度 / 四象限啮合损耗）",
        "dispersion_zh": "四象限啮合摩擦 mu_sym 可同型号作初值；内部动态柔度（7~26 Hz）与装机结构强耦合",
        "summary_zh": "含附加黏弹松弛支路、零静态偏置动态柔度模态及唯一受载齿面摩擦入口 mesh_quadrant_loss（mu_sym >= |mu_quad| >= 0）；整臂高精度应用通过多姿态带载录波联合标定。",
    },
    "thermal_compensation_candidate": {
        "tier": "candidate_unit_specific",
        "category": "温度流变修正（候选）",
        "dispersion_zh": "单机独立标定 gamma_eta_per_K 约 0.010~0.030 K⁻¹（暂不强制同型号共用）",
        "summary_zh": "单参数润滑脂流变温度修正候选（status='candidate'，默认 enable=false）：启用时按单机 t_ref_C 与 gamma_eta_per_K 对输入端与输出端流变阻尼同步乘 exp(-gamma_eta*(T-t_ref_C))，并计入永磁温漂 alpha_kt_per_K。",
    },
}


def classify_parameter(field_name: str) -> dict[str, Any]:
    """Return generality & calibration metadata for a parameter field name."""
    if field_name in PARAMETER_CLASSIFICATION:
        entry = dict(PARAMETER_CLASSIFICATION[field_name])
        tier_meta = CALIBRATION_TIERS[entry["tier"]]
        return {**entry, **tier_meta}
    raise KeyError(f"unknown parameter field {field_name!r}; known={tuple(PARAMETER_CLASSIFICATION)}")

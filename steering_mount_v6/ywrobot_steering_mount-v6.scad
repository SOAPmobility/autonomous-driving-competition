// ============================================================================
// CLE53 조향 마운트 v6 — YwRobot 공식 크기 (24 × 22 mm) 반영 2파트 일체형
// 단위: mm (바로 출력 가능한 cle53_housing_v6.stl, cle53_coupler_v6.stl 의 원본 소스)
//
// [최종 반영 치수]
// - YwRobot 로테이션 센서 PCB 공식 크기: 22 × 24 mm -> 상단 홈 22.6 × 24.6 mm (+0.6mm 공차)
// - 파트 1 (housing): 하단 Ø39.2mm (컵 내경 40mm 삽입) + 상단 칼라 Ø42mm + 양쪽 홈 날개 2개
// - 파트 2 (coupler): 2단 계단형 총 기장 50mm (하단 Ø10mm 봉 / 상단 Ø8mm 센서축)
// ============================================================================

$fn = 72;

// ---------------- 1. 보기 / 출력 파트 선택 ----------------
render_mode = "assembly";  // "assembly" | "cutaway" | "housing" | "coupler"
explode_mm  = 0;

// ---------------- 2. 실측 치수 변수 (mm) ----------------
cup_id         = 40.0;     // 차량 원형 컵 안쪽 지름 (4cm)
cup_od         = 60.0;     // 차량 원형 컵 바깥 지름 (6cm)
cup_h          = 35.0;     // 차량 원형 컵 높이 (3.5cm)
cup_tol        = 0.4;

notch_w        = 20.0;     // 컵 양쪽 홈 가로 (2cm)
notch_d        = 10.0;     // 컵 양쪽 홈 세로 (1cm)
notch_h        = 15.0;     // 컵 양쪽 홈 높이 (1.5cm)
notch_tol      = 0.4;

// [파트 1: 일체형 원통 하우징]
housing_od     = cup_id - cup_tol * 2; // Ø39.2mm (컵 내부 삽입부)
top_od         = 42.0;                 // Ø42.0mm (상단 림 걸침 + 22×24mm 홈 벽두께 확보)
wall_t         = 3.0;
housing_id     = housing_od - wall_t * 2; // Ø33.2mm
housing_h      = 42.0;                 // 총 높이 42mm
top_thick      = 8.0;                  // 막힌 상판 두께 (Z = 34 ~ 42)

// [YwRobot 공식 크기 22 × 24 mm 상단 포켓]
pcb_w          = 22.6;     // 공식 22mm + 공차 0.6mm
pcb_l          = 24.6;     // 공식 24mm + 공차 0.6mm
pcb_pocket_d   = 4.5;      // 상단 사각 홈 깊이 (Z = 37.5 ~ 42)
pcb_pot_offset = 1.0;      // 회전축 중심 ~ 기판 중심 오프셋
shaft_pass_d   = 14.5;     // 중앙 커플러 상단/센서축 통과 홀
cable_slot_w   = 13.0;     // 3핀 점퍼선 출구 폭

// [파트 2: 2단 계단형 50mm 커플러]
coupler_len    = 50.0;     // 총 기장 5cm
bot_od         = 18.0;     // 하단 넓은 쪽 외경
bot_len        = 30.0;     // 하단 길이
top_od_c       = 13.5;     // 상단 좁은 쪽 외경
top_len        = coupler_len - bot_len; // 20mm

rod_d          = 10.0;     // 조향 구동축 지름 (1cm)
rod_tol        = 0.35;
rod_depth      = 24.0;

sensor_shaft_d = 8.0;      // 로테이션 센서축 지름 (0.8cm)
sensor_tol     = 0.30;
sensor_depth   = 21.0;

// ---------------- 3. 파트 1: 일체형 원통 하우징 ----------------
module one_piece_housing() {
    wing_w = notch_w - notch_tol * 2; // 19.2mm
    wing_d = notch_d - notch_tol * 2; // 9.2mm
    wing_h = notch_h - 1.0;           // 14.0mm

    difference() {
        union() {
            // 하단 컵 삽입 원통 (Z = 0 ~ 35)
            cylinder(d = housing_od, h = cup_h);
            // 상단 칼라 원통 (Z = 35 ~ 42, Ø42mm)
            translate([0, 0, cup_h])
                cylinder(d = top_od, h = housing_h - cup_h);
            // 양쪽 대칭 홈 고정 날개 2개 (Z = 21 ~ 35)
            for (sx = [-1, 1]) {
                translate([sx * (housing_od / 2 + wing_d / 2 - 1.5), 0, cup_h - wing_h / 2])
                    cube([wing_d + 3.0, wing_w, wing_h], center = true);
            }
        }

        // 하단 뚫린 내부 공간 (Z = 0 ~ 34)
        translate([0, 0, -1])
            cylinder(d = housing_id, h = housing_h - top_thick + 1);

        // 상단 YwRobot (22 × 24 mm) 사각 포켓 (Z = 37.5 ~ 42)
        translate([-pcb_w / 2, -pcb_l / 2 + pcb_pot_offset, housing_h - pcb_pocket_d])
            cube([pcb_w, pcb_l, pcb_pocket_d + 1]);

        // 중앙 축 통과 홀
        translate([0, 0, housing_h - top_thick - 1])
            cylinder(d = shaft_pass_d, h = top_thick + 2);

        // 점퍼선(3핀) 출구 슬롯
        translate([-cable_slot_w / 2, pcb_l / 2 + pcb_pot_offset - 2, housing_h - pcb_pocket_d])
            cube([cable_slot_w, top_od / 2, pcb_pocket_d + 1]);
    }
}

// ---------------- 4. 파트 2: 2단 계단형 50mm 커플러 ----------------
module stepped_coupler() {
    difference() {
        union() {
            cylinder(d = bot_od, h = bot_len);
            translate([0, 0, bot_len])
                cylinder(d = top_od_c, h = top_len);
        }
        // 하단 홀: 조향 구동축 Ø10mm (+공차)
        translate([0, 0, -0.5])
            cylinder(d = rod_d + rod_tol, h = rod_depth + 0.5);
        // 상단 홀: 로테이션 센서축 Ø8mm (+공차)
        translate([0, 0, coupler_len - sensor_depth])
            cylinder(d = sensor_shaft_d + sensor_tol, h = sensor_depth + 0.5);
    }
}

// ---------------- 5. 실행 ----------------
if (render_mode == "housing") {
    rotate([180, 0, 0]) translate([0, 0, -housing_h])
        one_piece_housing();
} else if (render_mode == "coupler") {
    stepped_coupler();
} else if (render_mode == "cutaway") {
    difference() {
        union() {
            color("#2563eb", 0.9) one_piece_housing();
            color("#ea580c") translate([0, 0, -5]) stepped_coupler();
        }
        translate([-50, -50, -10]) cube([100, 50, 80]);
    }
} else {
    color("#2563eb", 0.85) translate([0, 0, explode_mm * 0.8]) one_piece_housing();
    color("#ea580c") translate([0, 0, -5]) stepped_coupler();
}

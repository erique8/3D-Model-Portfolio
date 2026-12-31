z/*
  Rolling Without Slipping / 纯滚动课堂教具
  单位：mm；不含周长条、齿轮、轴承。

  使用：F5 预览；修改 part 后 F6 渲染，再导出 STL。
  part="wheel"：打印 1 个，侧面平放、色标槽朝上。
  part="track_segment"：segment_number=1、2、3 各打印 1 个。
  part="track_full"：整根轨道，仅适用于足够大的打印平台。
  part="assembly"：装配及滚动位置预览，不作为打印摆盘。

  改 wheel_radius 后，刻度和自动轨道长度一起更新。
  x = R * theta；theta 必须换算成弧度。
  OpenSCAD 的 sin/cos 和 rotate() 仍然使用角度。
  颜色只作预览；STL 不保存颜色。凹槽打印后可用笔上色。
*/

/* [显示和导出] */
part = "assembly"; // [assembly,wheel,track_segment,track_full]
segment_number = 1; // [1:1:3]
roll_angle = 90; // [0:1:360]

/* [轮子] */
wheel_radius = 40;
wheel_width = 22;
rim_thickness = 5;
hub_radius = 9;
spoke_count = 6;
spoke_width = 5;
marker_width = 2.4;
marker_depth = 0.6;

/* [轨道] */
segment_count = 3;
segment_length_override = 0; // 0=自动计算；非零时为每段长度
end_clearance = 10;
base_thickness = 4;
lane_side_clearance = 2; // 轮子与两侧挡边的单边间隙
rail_thickness = 3;
rail_height = 4;
ruler_width = 26;
rear_margin = 16;
end_stop_thickness = 3;

/* [拼接与刻度] */
joint_depth = 7;
joint_neck_width = 8;
joint_tip_width = 12;
joint_clearance = 0.25; // 燕尾插槽单边放大量；需按打印机试配
engrave_depth = 0.6;
minor_tick_spacing = 5;
font_name = "Liberation Sans:style=Bold";
formula_font_size = 3.6;
angle_font_size = 3.0;

/* [Hidden] */
pi_value = 3.141592653589793;
eps = 0.02;
$fn = 240;

function radians(degrees) = degrees * pi_value / 180;
function displacement(degrees) = wheel_radius * radians(degrees);

one_turn_distance = 2 * pi_value * wheel_radius;
start_x = wheel_radius + end_clearance;
minimum_track_length = 2 * wheel_radius + one_turn_distance
                       + 2 * end_clearance;
segment_length = segment_length_override > 0
    ? segment_length_override
    : ceil(minimum_track_length / segment_count / 5) * 5 + 5;
track_length = segment_count * segment_length;
lane_width = wheel_width + 2 * lane_side_clearance;
lane_front_y = ruler_width + rail_thickness;
wheel_center_y = lane_front_y + lane_width / 2;
rear_rail_y = lane_front_y + lane_width;
track_width = rear_rail_y + rail_thickness + rear_margin;
joint_centers_y = [ruler_width / 2,
                  rear_rail_y + rail_thickness + rear_margin / 2];
formula_labels = ["0", "piR/2", "piR", "3piR/2", "2piR"];

assert(wheel_radius > rim_thickness + hub_radius + 2,
       "轮半径过小：请调整轮缘厚度或轮毂半径。");
assert(wheel_width > marker_depth && marker_depth > 0);
assert(spoke_count >= 3 && spoke_count == floor(spoke_count));
assert(spoke_width >= marker_width + 1);
assert(segment_count >= 1 && segment_count == floor(segment_count));
assert(segment_length > 2 * joint_depth + 10);
assert(segment_number >= 1 && segment_number <= segment_count
       && segment_number == floor(segment_number));
assert(end_clearance >= end_stop_thickness + 1);
assert(track_length >= minimum_track_length,
       "轨道太短：增加分段长度、段数，或将长度覆盖值设为 0。");
assert(engrave_depth > 0 && engrave_depth < base_thickness);
assert(minor_tick_spacing > 0 && lane_side_clearance > 0);
assert(joint_depth > joint_clearance && joint_clearance >= 0);
assert(joint_tip_width > joint_neck_width && joint_neck_width > 0);
assert(joint_tip_width + 2 * joint_clearance < rear_margin);
assert(joint_tip_width + 2 * joint_clearance < ruler_width);
assert(roll_angle >= 0 && roll_angle <= 360);
assert(part == "assembly" || part == "wheel"
       || part == "track_segment" || part == "track_full",
       "part 只能为 assembly / wheel / track_segment / track_full。");

echo(wheel_diameter_mm = 2 * wheel_radius,
     one_turn_mm = one_turn_distance,
     track_length_mm = track_length,
     segment_length_mm = segment_length,
     segment_width_mm = track_width,
     segment_with_tab_mm = segment_length
         + (segment_count > 1 ? joint_depth : 0));

// 标记沿局部 +X 方向，落在一根完整辐条上；不切穿外轮缘。
module marker_shape(height) {
    union() {
        cylinder(r = marker_width, h = height);
        translate([0, -marker_width / 2, 0])
            cube([wheel_radius - 2, marker_width, height]);
    }
}

// 打印坐标：轮轴沿 Z，底面 z=0，刻槽面在 z=wheel_width。
module wheel() {
    difference() {
        union() {
            difference() {
                cylinder(r = wheel_radius, h = wheel_width);
                translate([0, 0, -eps])
                    cylinder(r = wheel_radius - rim_thickness,
                             h = wheel_width + 2 * eps);
            }
            cylinder(r = hub_radius, h = wheel_width);
            for (a = [0 : spoke_count - 1])
                rotate([0, 0, a * 360 / spoke_count])
                    translate([0, -spoke_width / 2, 0])
                        cube([wheel_radius - rim_thickness / 2,
                              spoke_width, wheel_width]);
        }
        translate([0, 0, wheel_width - marker_depth])
            marker_shape(marker_depth + eps);
    }
}

// 燕尾位于标尺带及后侧空白带，避开轮子的接地路径。
// 沿 Z 方向将两段压合；接头与底板等厚，不需要支撑。
module dovetail_2d() {
    polygon([
        [-eps,       -joint_neck_width / 2],
        [joint_depth, -joint_tip_width / 2],
        [joint_depth,  joint_tip_width / 2],
        [-eps,        joint_neck_width / 2]
    ]);
}

module scale_marks() {
    // 所有位置使用完整轨道的坐标，分段时不会重新归零。
    translate([0, 0, base_thickness - engrave_depth])
        linear_extrude(height = engrave_depth + eps) {
            for (i = [0 : floor(one_turn_distance / minor_tick_spacing)])
                translate([start_x + i * minor_tick_spacing - 0.22,
                           ruler_width - 4, 0])
                    square([0.44, 3]);
            for (q = [0 : 4]) {
                x_mark = start_x + q * one_turn_distance / 4;
                translate([x_mark - 0.4, ruler_width - 10, 0])
                    square([0.8, 9]);
                translate([x_mark, 11, 0])
                    text(formula_labels[q], size = formula_font_size,
                         font = font_name, halign = "center", valign = "center");
                translate([x_mark, 4.5, 0])
                    text(str(q * 90, " deg"), size = angle_font_size,
                         font = font_name, halign = "center", valign = "center");
            }
        }
}

// 一段轨道的基本轮廓。i 是从 0 开始的内部序号。
module track_blank(length, left_stop, right_stop) {
    union() {
        cube([length, track_width, base_thickness]);
        for (y = [ruler_width, rear_rail_y])
            translate([0, y, base_thickness - eps])
                cube([length, rail_thickness, rail_height + eps]);
        if (left_stop)
            translate([0, ruler_width, base_thickness - eps])
                cube([end_stop_thickness,
                      lane_width + 2 * rail_thickness, rail_height + eps]);
        if (right_stop)
            translate([length - end_stop_thickness, ruler_width,
                       base_thickness - eps])
                cube([end_stop_thickness,
                      lane_width + 2 * rail_thickness, rail_height + eps]);
    }
}

module track_segment(i) {
    difference() {
        union() {
            track_blank(segment_length, i == 0, i == segment_count - 1);
            if (i < segment_count - 1)
                for (y = joint_centers_y)
                    translate([segment_length, y, 0])
                        linear_extrude(height = base_thickness)
                            dovetail_2d();
        }
        if (i > 0)
            for (y = joint_centers_y)
                translate([0, y, -eps])
                    linear_extrude(height = base_thickness + 2 * eps)
                        offset(delta = joint_clearance)
                            dovetail_2d();
        translate([-i * segment_length, 0, 0]) scale_marks();
    }
}

module track_full() {
    difference() {
        track_blank(track_length, true, true);
        scale_marks();
    }
}

module assembly() {
    for (i = [0 : segment_count - 1])
        color(i % 2 == 0 ? "LightSteelBlue" : "LightBlue")
            translate([i * segment_length, 0, 0]) track_segment(i);

    // 0° 时色标向下；向右滚动时，侧视色标顺时针转。
    // 仅预览时抬高 0.05 mm，避免轮缘与轨道相切的显示问题。
    translate([start_x + displacement(roll_angle),
               wheel_center_y + wheel_width / 2,
               base_thickness + wheel_radius + 0.05])
        rotate([90, 0, 0])
            rotate([0, 0, -90 - roll_angle]) {
                color("SlateGray") wheel();
                color("Crimson")
                    translate([0, 0, wheel_width - marker_depth + eps])
                        marker_shape(marker_depth);
            }
}

if (part == "wheel") wheel();
else if (part == "track_segment") track_segment(segment_number - 1);
else if (part == "track_full") track_full();
else assembly();

/*
  修正版：完整闭合管壁的变径弯管，两端开口。单位 mm，无外部库。
  圆形截面片 + 轴向拉杆，从各自端口插入和抽出；管壁不开槽。
  assembly 是透明装配预览；打印请分别导出 tube、slice1、slice2。
  透明效果仅用于屏幕观察；STL 本身不包含透明材质。
*/

/* [输出] */
part = "assembly"; // [assembly,exploded,tube,slice1,slice2,half_a,half_b,fit_test]
slice_mode = "area"; // [area,equal_volume]

/* [管子尺寸] */
length_mm = 150;     // 管长，不含伸出端口的拉杆
diameter_1 = 38;     // 左端内径
diameter_2 = 26;     // 右端内径
rise_mm = 22;       // 右端中心比左端升高多少
straight_mm = 28;   // 两端水平恒径直管段，各自的长度
wall_mm = 2.4;      // 管壁厚度

/* [可取出截面片] */
slice_1_mm = 3;         // 圆片轴向厚度
insert_mm = 14;        // 圆片内侧面离各自端口的距离
radial_clearance = 0.30; // 圆片单边径向间隙
rod_mm = 6;            // 拉杆直径，方向沿端口轴线
handle_mm = 25;        // 拉杆额外伸出端口的长度
grip_mm = 10;          // 杆末端加粗手柄的直径
grip_length = 8;       // 加粗手柄长度

/* [显示] */
tube_alpha = 0.28;     // F5 预览透明度；1 为不透明，不改变打印材质
show_labels = true;
curve_steps = 40;
circle_segments = 80; // 建议为 4 的倍数

/* [Hidden] */
$fn = circle_segments;
eps = 0.03;
t1 = slice_1_mm;
t2 = slice_mode == "equal_volume" ? t1*pow(diameter_1/diameter_2,2) : t1;
z0 = diameter_1/2+wall_mm;
xs = concat([0,straight_mm],
    [for(i=[1:curve_steps]) straight_mm+(length_mm-2*straight_mm)*i/curve_steps],
    [length_mm]);
nr = len(xs);
nn = circle_segments;

function u(x) = min(1,max(0,(x-straight_mm)/(length_mm-2*straight_mm)));
function s(x) = let(v=u(x)) v*v*(3-2*v);
function rr(x) = (diameter_1+(diameter_2-diameter_1)*s(x))/2;
function zz(x) = z0+rise_mm*s(x);
function tilt(x) = let(v=u(x)) atan(rise_mm*6*v*(1-v)/(length_mm-2*straight_mm));
// 圆面垂直于中心线切向；两端圆面均垂直于 X 轴。
function ring_point(x,r,j) = let(a=360*j/nn,b=tilt(x))
    [x-r*sin(b)*sin(a), r*cos(a), zz(x)+r*cos(b)*sin(a)];
function idx(k,i,j) = k*nr*nn+i*nn+(j%nn);

assert(length_mm>2*straight_mm && straight_mm>8,"总长必须大于两个直段长度之和");
assert(min(diameter_1,diameter_2)>16 && wall_mm>=1.2,"内径或壁厚太小");
assert(curve_steps>=12 && nn>=32 && nn%4==0,"请使用足够的分段，圆周分段为4的倍数");
assert(radial_clearance>0 && radial_clearance<1,"单边间隙建议0.2到0.5 mm");
assert(min(t1,t2)>=1.6 && insert_mm>max(t1,t2)+2 && insert_mm<straight_mm-3,
       "圆片必须完全位于端部直段：调整片厚、插入深度或直段长度");
assert(rod_mm>=4 && grip_mm>=rod_mm && grip_mm<min(diameter_1,diameter_2)-2,
       "拉杆或手柄直径不合适");
assert(grip_length>=grip_mm-rod_mm && handle_mm>grip_length+2,
       "手柄太短，或加粗过于突然");
assert(abs(rise_mm)<length_mm-2*straight_mm,"升高量太大，请加长过渡段");
assert(slice_mode=="area" || slice_mode=="equal_volume","未知 slice_mode");
assert(part=="assembly" || part=="exploded" || part=="tube" || part=="body" || part=="slice1"
    || part=="slice2" || part=="half_a" || part=="half_b" || part=="fit_test","未知 part");

echo("Disc thicknesses mm",t1,t2);
echo("Nominal areas mm^2",PI*diameter_1*diameter_1/4,PI*diameter_2*diameter_2/4);

// 完整环形管壁：外皮、内皮及两端环形端面，没有侧面开口。
module tube() {
    points=[for(k=[0:1],i=[0:nr-1],j=[0:nn-1])
        ring_point(xs[i],rr(xs[i])+(k==0?wall_mm:0),j)];
    faces=concat(
        [for(i=[0:nr-2],j=[0:nn-1])
            [idx(0,i,j),idx(0,i,j+1),idx(0,i+1,j+1)]],
        [for(i=[0:nr-2],j=[0:nn-1])
            [idx(0,i,j),idx(0,i+1,j+1),idx(0,i+1,j)]],
        [for(i=[0:nr-2],j=[0:nn-1])
            [idx(1,i,j),idx(1,i+1,j+1),idx(1,i,j+1)]],
        [for(i=[0:nr-2],j=[0:nn-1])
            [idx(1,i,j),idx(1,i+1,j),idx(1,i+1,j+1)]],
        [for(j=[0:nn-1]) [idx(0,0,j),idx(1,0,j+1),idx(0,0,j+1)]],
        [for(j=[0:nn-1]) [idx(0,0,j),idx(1,0,j),idx(1,0,j+1)]],
        [for(j=[0:nn-1]) [idx(0,nr-1,j),idx(0,nr-1,j+1),idx(1,nr-1,j+1)]],
        [for(j=[0:nn-1]) [idx(0,nr-1,j),idx(1,nr-1,j+1),idx(1,nr-1,j)]]
    );
    // OpenSCAD 使用从实体外侧看为顺时针的面序。
    polyhedron(points=points,faces=[for(f=faces) [f[2],f[1],f[0]]],convexity=12);
}

// 圆片贴床、拉杆朝上，一件打印；杆根与圆片有实体重叠。
module plunger(d,t,label) {
    rod_length=insert_mm+handle_mm;
    tip=t+rod_length;
    difference() {
        union() {
            cylinder(d=d-2*radial_clearance,h=t);
            translate([0,0,t-eps]) cylinder(d=rod_mm,h=rod_length+eps);
            translate([0,0,tip-grip_length])
                cylinder(d1=rod_mm,d2=grip_mm,h=grip_length/2);
            translate([0,0,tip-grip_length/2]) cylinder(d=grip_mm,h=grip_length/2);
        }
        // 浅环线与端口对齐时，圆片到达 insert_mm 深度。
        translate([0,0,insert_mm-0.35]) difference() {
            cylinder(d=rod_mm+2,h=0.7);
            translate([0,0,-eps]) cylinder(d=rod_mm-0.5,h=0.7+2*eps);
        }
        if(show_labels)
            translate([0,d/4,t-0.45]) linear_extrude(0.45+eps)
                text(label,size=d/6,halign="center",valign="center");
    }
}

module installed_slice_1(pull=0) {
    translate([insert_mm-pull,0,zz(0)]) rotate([0,-90,0]) plunger(diameter_1,t1,"A1");
}
module installed_slice_2(pull=0) {
    translate([length_mm-insert_mm+pull,0,zz(length_mm)]) rotate([0,90,0])
        plunger(diameter_2,t2,"A2");
}

// 大端圆环贴床、管轴总体朝上；默认缓弯无需内部支撑。
module tube_print() {
    translate([z0,0,0]) rotate([0,-90,0]) tube();
}

// 可选制造分件：纵向两半，清除支撑后粘合成为闭合管。
module half_print(sign=1) {
    rotate([sign*90,0,0]) intersection() {
        tube();
        translate([-length_mm,sign>0?0:-2*length_mm,-2*length_mm])
            cube([3*length_mm,2*length_mm,5*length_mm]);
    }
}

module fit_test() {
    difference() {
        cylinder(d=diameter_1+2*wall_mm,h=10);
        translate([0,0,-eps]) cylinder(d=diameter_1,h=10+2*eps);
    }
    translate([diameter_1+2*wall_mm+8,0,0]) plunger(diameter_1,t1,"A1");
}

if(part=="assembly") {
    color([0.35,0.72,0.91,tube_alpha]) tube();
    color([1,0.43,0.10]) installed_slice_1();
    color([1,0.70,0.05]) installed_slice_2();
}
if(part=="exploded") {
    color([0.35,0.72,0.91]) tube();
    color([1,0.43,0.10]) installed_slice_1(insert_mm+16);
    color([1,0.70,0.05]) installed_slice_2(insert_mm+16);
}
if(part=="tube" || part=="body") tube_print();
if(part=="slice1") plunger(diameter_1,t1,"A1");
if(part=="slice2") plunger(diameter_2,t2,"A2");
if(part=="half_a") half_print(1);
if(part=="half_b") half_print(-1);
if(part=="fit_test") fit_test();

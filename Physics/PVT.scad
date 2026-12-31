/*
  理想气体 P-V-T 可拆课堂教具：实心板与连续曲面版 / OpenSCAD 2021.01+
  坐标 X=V, Y=T, Z=P；固定物质的量 n。
  p=P/P0, v=V/V0, t=T/T0, P0*V0=n*R*T0 -> p*v=t.
  本模型只截取 0.5 <= p,v,t <= 2 的有限曲面。

  使用：改 part，F5预览，F6渲染，文件 -> 导出 -> STL。
  assembly/exploded 是装配查看，不能作为一个物体打印。
  STL 不保存颜色；连续曲面是一体零件，需在切片器配置支撑。
  实心指无网孔的板/薄壳外形；打印填充率在切片器中单独设置。
  图板的粗线是定参截线的投影，不是整个曲面的投影。
*/

/* [输出零件 / Output] */
part = "assembly"; // [assembly,exploded,frame,surface,panel_pv,panel_pt,panel_vt,stand,fit_coupon,print_layout,interference]
show_surface = true;
show_pv = true;
show_pt = true;
show_vt = true;
show_hardware = false; // 仅装配预览；磁铁不是打印零件

/* [打印配合 / Fit] */
fit = 0.25;             // 单侧间隙；先打印 fit_coupon 试配
panel_t = 4;           // v1连接已按4mm标定，保持此值
emboss_h = 0.8;
magnet_d = 5;          // 使用 5x2 mm 圆磁铁，共10枚
magnet_h = 2;
magnet_clearance = 0.20; // 磁铁孔的直径增加量
magnet_depth_extra = 0.10;

/* [曲面与图板 / Surface and panels] */
rib_d = 2.8;
boundary_d = 3.4;
reference_d = 4.2;
curve_segments = 32; // [16:64]
tube_sides = 12; // [8:20]
panel_style = "solid"; // [grid,solid]
surface_style = "solid"; // [solid,grid]
shell_t = 3;            // 连续曲面沿法向的厚度/mm
grid_rib_w = 1.2;
font_name = "Microsoft YaHei:style=Bold";

/* [Hidden] */
$fn = 32;
eps = 0.02;
outer = 150;
O = [12,12,12];
unit_mm = 60;
panel_L = 131.6;
margin = 6;
tab_w = 8;
tab_depth = 5;
tab_centres = [30,98];
base_h = 6;
p_axis_d = 6;
flat_axis_d = 4;
surface_pin_d = 3;
surface_pin_h = 5;
ear_h = 6;
panel_blue = [0.18,0.40,0.82];
panel_orange = [0.92,0.39,0.12];
panel_green = [0.15,0.62,0.34];
neutral = [0.70,0.74,0.78];
frame_color = [0.28,0.31,0.35];
graph_color = [0.96,0.96,0.93];
// [曲面锚点, 柱中心, 柱截面XY, 定位销XY, 磁铁XY]
supports = [
  [[132,72,42], [144,72],  [10,16], [144,76], [144,69]],
  [[72,132,132],[72,144],  [16,10], [76,144], [69,144]],
  [[132,132,72],[144,144], [12,12], [147,147],[142,142]]
];

assert(panel_t == 4, "v1 joints are calibrated for panel_t=4; keep this value");
assert(magnet_d == 5 && magnet_h == 2, "v1 seats require 5x2 mm magnets");
assert(fit >= 0.10 && fit <= 0.60, "Use a practical per-side fit clearance");
assert(curve_segments >= 12 && tube_sides >= 8);
assert(shell_t >= 2.5 && shell_t <= 4, "Use shell_t between 2.5 and 4mm");

function S(v,t,p) = O + unit_mm*[v,t,p];
function mix(a,b,q) = a+(b-a)*q;
function unit(a) = a/norm(a);
function tangent(ps,i) = unit(ps[min(i+1,len(ps)-1)]-ps[max(i-1,0)]);
function iso_t(c,n=curve_segments) =
  let(lo=max(0.5,c/2), hi=min(2,2*c))
  [for(i=[0:n]) let(v=mix(lo,hi,i/n)) S(v,c,c/v)];
function iso_v(c) =
  let(lo=max(0.5,0.5*c), hi=min(2,2*c))
  [S(c,lo,lo/c),S(c,hi,hi/c)];
function iso_p(c) =
  let(lo=max(0.5,0.5/c), hi=min(2,2/c))
  [S(lo,c*lo,c),S(hi,c*hi,c)];

// 封闭管体：固定曲线所在平面的法线，避免截面翻转。
// polyhedron 的面按 OpenSCAD 的外观顺时针规则排列。
module tube(ps,d,plane_n,sides=tube_sides) {
  N=len(ps);
  verts=concat([for(i=[0:N-1],j=[0:sides-1])
    let(a=360*j/sides, b1=unit(plane_n),
        b2=unit(cross(tangent(ps,i),b1)))
    ps[i]+d/2*(cos(a)*b1+sin(a)*b2)], [ps[0],ps[N-1]]);
  faces=concat(
    [for(j=[0:sides-1]) [N*sides,j,(j+1)%sides]],
    [for(i=[0:N-2],j=[0:sides-1]) each [
      [i*sides+j,(i+1)*sides+j,(i+1)*sides+(j+1)%sides],
      [i*sides+j,(i+1)*sides+(j+1)%sides,i*sides+(j+1)%sides]]],
    [for(j=[0:sides-1]) [N*sides+1,(N-1)*sides+(j+1)%sides,(N-1)*sides+j]]
  );
  polyhedron(points=verts,faces=faces,convexity=12);
}

module rod(a,b,d) {
  hull() {
    translate(a) sphere(d=d,$fn=16);
    translate(b) sphere(d=d,$fn=16);
  }
}

// 连续曲面：包含v=1的两段采样，以准确保留t上下边界的折点。
// X=V,Y=T,Z=P，等比例下正法向为 unit([p/v,-1/v,1])。
function shell_v(i,n) = i<=n ? 0.5+0.5*i/n : 1+(i-n)/n;
function shell_state(i,j,n,nq) =
  let(v=shell_v(i,n), lo=max(0.5,0.5*v), hi=min(2,2*v), t=mix(lo,hi,j/nq))
  [v,t,t/v];
function shell_idx(i,j,nq) = i*(nq+1)+j;

module continuous_shell() {
  n=curve_segments;
  nv=2*n;
  nq=16;
  layer_count=(nv+1)*(nq+1);
  vertices=[for(side=[1,-1],i=[0:nv],j=[0:nq])
    let(s=shell_state(i,j,n,nq), normal=unit([s[2]/s[0],-1/s[0],1]))
    S(s[0],s[1],s[2])+side*shell_t/2*normal];
  // 沿参数域边界逆时针走一圈；四边对应六段物理裁切边。
  loop_ids=concat(
    [for(i=[0:nv]) shell_idx(i,0,nq)],
    [for(j=[1:nq]) shell_idx(nv,j,nq)],
    [for(i=[nv-1:-1:0]) shell_idx(i,nq,nq)],
    [for(j=[nq-1:-1:1]) shell_idx(0,j,nq)]);
  faces=concat(
    [for(i=[0:nv-1],j=[0:nq-1])
      let(a=shell_idx(i,j,nq),b=shell_idx(i+1,j,nq),
          c=shell_idx(i+1,j+1,nq),d=shell_idx(i,j+1,nq)) each
      [[a,d,c],[a,c,b],
       [layer_count+a,layer_count+b,layer_count+c],
       [layer_count+a,layer_count+c,layer_count+d]]],
    [for(k=[0:len(loop_ids)-1])
      let(a=loop_ids[k],b=loop_ids[(k+1)%len(loop_ids)]) each
      [[a,b,layer_count+b],[a,layer_count+b,layer_count+a]]]
  );
  polyhedron(points=vertices,faces=faces,convexity=16);
}

module surface_module() {
  difference() {
    union() {
      color(neutral) union() {
        if(surface_style=="solid") continuous_shell();
        else for(k=[0:6]) let(c=0.5+k*0.25)
            if(abs(c-1)>0.001) {
              tube(iso_t(c),rib_d,[0,1,0]);
              tube(iso_v(c),rib_d,[1,0,0]);
            }
        // 不能遗漏由 p=0.5 和 p=2 截出的两条边。
        for(c=[0.5,2]) tube(iso_p(c),boundary_d,[0,0,1]);
        for(c=[0.5,2]) {
          tube(iso_t(c),boundary_d,[0,1,0]);
          tube(iso_v(c),boundary_d,[1,0,0]);
        }
        for(s=supports) {
          a=s[0]; c=s[1]; sz=s[2]; bottom=a[2]-ear_h/2;
          rod(a,[c[0],c[1],a[2]],6);
          translate([c[0]-sz[0]/2,c[1]-sz[1]/2,bottom])
            cube([sz[0],sz[1],ear_h]);
        }
      }
      color(panel_blue) tube(iso_t(1),reference_d,[0,1,0]);
      color(panel_orange) tube(iso_v(1),reference_d,[1,0,0]);
      color(panel_green) tube(iso_p(1),reference_d,[0,0,1]);
      // 六个边界转角加圆结点，增强接头并包住端盖相交处的数值细片。
      for(vtp=[[0.5,0.5,1],[0.5,1,2],[1,2,2],[2,2,1],[2,1,0.5],[1,0.5,0.5]])
        color(vtp[1]==1 ? panel_blue : vtp[0]==1 ? panel_orange : panel_green)
          translate(S(vtp[0],vtp[1],vtp[2])) sphere(d=5,$fn=24);
      color(graph_color) translate(S(1,1,1)) sphere(d=6,$fn=24);
    }
    for(i=[0:len(supports)-1]) let(s=supports[i]) {
      bottom=s[0][2]-ear_h/2;
      // 一圆孔、一长孔、一宽松孔，降低三点定位过约束。
      if(i==1) hull() for(q=[-1,1])
        translate([s[3][0]-q/sqrt(2),s[3][1]+q/sqrt(2),bottom-eps])
          cylinder(d=surface_pin_d+2*fit,h=ear_h+2*eps);
      else translate([s[3][0],s[3][1],bottom-eps])
        cylinder(d=i==2 ? surface_pin_d+4*fit+0.2 : surface_pin_d+2*fit,
          h=ear_h+2*eps);
      translate([s[4][0],s[4][1],bottom-eps])
        cylinder(d=magnet_d+magnet_clearance,h=magnet_h+magnet_depth_extra+eps);
    }
  }
}

module cyl_y(p,d,h) { translate(p) rotate([-90,0,0]) cylinder(d=d,h=h); }
module cyl_x(p,d,h) { translate(p) rotate([0,90,0]) cylinder(d=d,h=h); }

module frame() {
  difference() {
    union() {
      difference() {
        cube([outer,outer,base_h]);
        translate([14,14,-eps]) cube([outer-28,outer-28,base_h+2*eps]);
      }
      // 三根真正共点的坐标轴，图板上的槽只作避让，不承担定位。
      translate([O[0],O[1],0]) cylinder(d=p_axis_d,h=139);
      cyl_x(O,flat_axis_d,127);
      cyl_y(O,flat_axis_d,127);
      translate([12,12,139]) cylinder(d1=8,d2=0,h=8);
      translate([139,12,12]) rotate([0,90,0]) cylinder(d1=7,d2=0,h=8);
      translate([12,139,12]) rotate([-90,0,0]) cylinder(d1=7,d2=0,h=8);
      translate([138,8,0]) cube([5,6,12]);
      translate([8,138,0]) cube([6,5,12]);
      // 竖板的磁吸靠柱：不让磁力单独承受倾覆。
      translate([21,0,0]) cube([10,7,130]);
      translate([21,7-eps,121]) cube([10,1+eps,9]);
      translate([0,21,0]) cube([8,10,130]);
      for(s=supports) {
        top=s[0][2]-ear_h/2; c=s[1]; sz=s[2];
        translate([c[0]-sz[0]/2,c[1]-sz[1]/2,base_h-eps])
          cube([sz[0],sz[1],top-base_h+eps]);
        translate([s[3][0],s[3][1],top-eps])
          cylinder(d=surface_pin_d,h=surface_pin_h+eps);
      }
      // 底板两处独立短定位销；托台只接触没有文字的外框。
      for(p=[[134,90],[90,134]]) {
        translate([p[0]-4,p[1]-4,0]) cube([8,8,8]);
        translate([p[0],p[1],8-eps]) cylinder(d=3,h=3+eps);
      }
      for(p=[[8.5,8.5],[136,136]])
        translate([p[0]-1.5,p[1]-1.5,0]) cube([3,3,8]);
      translate([119,1,base_h-eps]) linear_extrude(0.8+eps)
        text("V",size=5,font=font_name);
      translate([1,119,base_h-eps]) linear_extrude(0.8+eps)
        text("T",size=5,font=font_name);
      translate([54,2,base_h-eps]) linear_extrude(0.8+eps)
        text("PV = nRT",size=4,font=font_name);
    }
    // 2x2 个短槽，槽底保留1mm；插舌直接从上方插入。
    for(c=tab_centres) {
      translate([6+c-tab_w/2-fit,8-fit,1-eps])
        cube([tab_w+2*fit,panel_t+2*fit,5+2*eps]);
      translate([8-fit,6+c-tab_w/2-fit,1-eps])
        cube([panel_t+2*fit,tab_w+2*fit,5+2*eps]);
    }
    for(s=supports) {
      top=s[0][2]-ear_h/2;
      translate([s[4][0],s[4][1],top-magnet_h-magnet_depth_extra])
        cylinder(d=magnet_d+magnet_clearance,h=magnet_h+magnet_depth_extra+eps);
    }
    cyl_y([26,8-magnet_h-magnet_depth_extra,126],
      magnet_d+magnet_clearance,magnet_h+magnet_depth_extra+eps);
    cyl_x([8-magnet_h-magnet_depth_extra,26,126],
      magnet_d+magnet_clearance,magnet_h+magnet_depth_extra+eps);
  }
}

module panel_base_2d() {
  union() {
    if(panel_style=="solid") square([panel_L,panel_L]);
    else {
      difference() {
        square([panel_L,panel_L]);
        translate([6,6]) square([panel_L-12,panel_L-12]);
      }
      for(k=[0:8]) {
        translate([margin+15*k-grid_rib_w/2,0]) square([grid_rib_w,panel_L]);
        translate([0,margin+15*k-grid_rib_w/2]) square([panel_L,grid_rib_w]);
      }
    }
    // 字标下有实体小底带，避免文字变成悬空小零件。
    translate([7,103]) square([10,19]);
    translate([101,7]) square([21,10]);
    translate([8,38]) square([6,57]);
    translate([20,117]) circle(d=10,$fn=32);
    translate([20,120]) circle(d=10,$fn=32);
  }
}

module path2d(ps,w) {
  for(i=[0:len(ps)-2]) hull() {
    translate(ps[i]) circle(d=w,$fn=16);
    translate(ps[i+1]) circle(d=w,$fn=16);
  }
}

function graph_points(kind) =
  kind=="pv" ? [for(i=[0:curve_segments]) let(v=mix(0.5,2,i/curve_segments))
    [margin+60*v,margin+60/v]] :
  [[margin+30,margin+30],[margin+120,margin+120]];

module panel_graph_2d(kind) {
  ulabel = kind=="pv" ? "V" : "T";
  vlabel = kind=="vt" ? "V" : "P";
  union() {
    translate([margin,margin]) square([120,1.6]);
    translate([margin,margin]) square([1.6,120]);
    translate([126,margin+0.8]) polygon([[0,-2.6],[4,0],[0,2.6]]);
    translate([margin+0.8,126]) polygon([[-2.6,0],[0,4],[2.6,0]]);
    translate([108,10]) text(ulabel,size=6,font=font_name);
    translate([10,108]) text(vlabel,size=6,font=font_name);
    translate([kind=="vt" ? 13 : 12,43]) rotate(90)
      text(kind=="vt" ? "体积 V" : "压强 P",size=kind=="vt" ? 3 : 2.8,font=font_name);
    translate([50,kind=="pt" ? 9 : 2.8]) text(kind=="pv" ? "体积 V" : "热力学温度 T / K",
      size=2.4,font=font_name);
    title = kind=="pv" ? "P-V   T=T0" : kind=="pt" ? "P-T   V=V0" : "V-T   P=P0";
    translate([69,127.3]) text(title,size=3,font=font_name,halign="center");
    path2d(graph_points(kind),3.2);
    translate([66,66]) circle(d=5,$fn=24);
  }
}

// 在(U,W)截面切出斜接边；仅切板身，不切下面的插舌。
module uw_prism(poly,v0=0,vlen=panel_L+eps) {
  multmatrix([[1,0,0,0],[0,0,1,v0],[0,1,0,0],[0,0,0,1]])
    linear_extrude(vlen) polygon(poly);
}
module miter_cuts(kind) {
  if(kind=="pv" || kind=="vt") {
    uw_prism([[-1,-1],[7+fit,-1],[-1,7+fit]]);
    // 换U/V，给底边同样的斜接。
    multmatrix([[0,1,0,0],[1,0,0,0],[0,0,1,0],[0,0,0,1]])
      uw_prism([[-1,-1],[7+fit,-1],[-1,7+fit]]);
  } else {
    uw_prism([[-1,-1],[1+fit,-1],[8+fit,6],[-1,6]]);
    multmatrix([[0,1,0,0],[1,0,0,0],[0,0,1,0],[0,0,0,1]])
      uw_prism([[-1,-1],[1+fit,-1],[8+fit,6],[-1,6]]);
  }
}

module panel(kind) {
  difference() {
    union() {
      difference() {
        union() {
          color(kind=="pv"?panel_blue:kind=="pt"?panel_orange:panel_green)
            linear_extrude(panel_t) union() {
              panel_base_2d();
              if(kind=="pt") translate([48,8]) square([48,7]);
              // 曲线是全板厚的承力肋，不能只做0.8mm跨空凸线。
              path2d(graph_points(kind),3.2);
              translate([66,66]) circle(d=5,$fn=24);
            }
          color(graph_color) translate([0,0,panel_t-eps])
            linear_extrude(emboss_h+eps) panel_graph_2d(kind);
        }
        miter_cuts(kind);
      }
      if(kind!="vt") for(c=tab_centres)
        translate([c-tab_w/2,-tab_depth,0]) cube([tab_w,tab_depth+8,panel_t]);
    }
    // 共用坐标轴的圆槽。槽只作避让，装配基准是底部插舌。
    w = kind=="pt" ? panel_t : 0;
    dvert = kind=="vt" ? flat_axis_d : p_axis_d;
    cyl_y([margin,-tab_depth-1,w],dvert+2*fit,panel_L+tab_depth+2);
    cyl_x([-1,margin,w],flat_axis_d+2*fit,panel_L+2);
    if(kind=="pv") translate([20,120,panel_t-magnet_h-magnet_depth_extra])
      cylinder(d=magnet_d+magnet_clearance,h=magnet_h+magnet_depth_extra+eps);
    if(kind=="pt") translate([20,120,-eps])
      cylinder(d=magnet_d+magnet_clearance,h=magnet_h+magnet_depth_extra+eps);
    if(kind=="vt") {
      translate([margin,margin,-eps])
        cylinder(d=p_axis_d+2*fit,h=panel_t+emboss_h+2*eps);
      for(p=[[84,128],[128,84]]) translate([p[0],p[1],-eps])
        cylinder(d=3+2*fit,h=panel_t+emboss_h+2*eps);
      // 让两块竖板的插舌穿过底板边缘，四个小缺口均不切到粗线。
      for(c=tab_centres) {
        translate([-eps,c-tab_w/2-fit,-eps])
          cube([6.5,tab_w+2*fit,panel_t+emboss_h+2*eps]);
        translate([c-tab_w/2-fit,-eps,-eps])
          cube([tab_w+2*fit,6.5,panel_t+emboss_h+2*eps]);
      }
    }
  }
}

module place_panel(kind) {
  if(kind=="pv") translate([6,12,6]) rotate([90,0,0]) children();
  if(kind=="pt") translate([8,6,6]) rotate([90,0,90]) children();
  // 交换U/V并翻面：底板安装时标字朝下，拆出翻面后即为横T纵V。
  // 其投影依然准确：局部(U=T,V=V)->全局(X=V,Y=T)。
  if(kind=="vt") multmatrix([[0,1,0,6],[1,0,0,6],[0,0,-1,12],[0,0,0,1]]) children();
}

module stand() {
  difference() {
    union() {
      cube([28,42,5]);
      translate([0,7,0]) cube([28,28,20]);
    }
    translate([-eps,23,6]) rotate([10,0,0])
      cube([28+2*eps,panel_t+emboss_h+2*fit,26]);
  }
}

module fit_coupon() {
  union() {
    cube([25,20,panel_t]);
    translate([8.5,20,0]) cube([tab_w,tab_depth,panel_t]);
    translate([4,4,panel_t-eps]) cylinder(d=surface_pin_d,h=surface_pin_h+eps);
  }
  translate([35,0,0]) difference() {
    cube([25,20,6]);
    translate([8.5-fit,8-fit,1-eps])
      cube([tab_w+2*fit,panel_t+2*fit,5+2*eps]);
    translate([21,15,6-magnet_h-magnet_depth_extra])
      cylinder(d=magnet_d+magnet_clearance,h=magnet_h+magnet_depth_extra+eps);
    translate([4,15,1-eps]) cylinder(d=surface_pin_d+2*fit,h=5+2*eps);
  }
}

module hardware_preview() {
  color([0.65,0.66,0.69]) {
    for(s=supports) {
      top=s[0][2]-ear_h/2;
      for(z=[top-magnet_h,top]) translate([s[4][0],s[4][1],z])
        cylinder(d=magnet_d,h=magnet_h);
    }
    cyl_y([26,8-magnet_h,126],magnet_d,2*magnet_h);
    cyl_x([8-magnet_h,26,126],magnet_d,2*magnet_h);
  }
}

module assembly(ex=0) {
  color(frame_color) frame();
  if(show_surface) translate([0,0,ex*38]) surface_module();
  if(show_pv) translate([0,-ex*60,ex*8]) place_panel("pv") panel("pv");
  if(show_pt) translate([-ex*60,0,ex*8]) place_panel("pt") panel("pt");
  if(show_vt) translate([ex*35,ex*35,-ex*25]) place_panel("vt") panel("vt");
  if(show_hardware && ex==0) hardware_preview();
}

module interference() {
  // 正体积干涉检查；接触面不应生成 STL。用于验证，不是打印件。
  color("red") union() {
    for(k=["pv","pt","vt"]) intersection() {
      frame(); place_panel(k) panel(k);
    }
    for(pair=[["pv","pt"],["pv","vt"],["pt","vt"]]) intersection() {
      place_panel(pair[0]) panel(pair[0]);
      place_panel(pair[1]) panel(pair[1]);
    }
    if(show_surface) {
      intersection() {frame(); surface_module();}
      for(k=["pv","pt","vt"]) intersection() {
        surface_module(); place_panel(k) panel(k);
      }
    }
  }
}

if(part=="assembly") assembly();
else if(part=="exploded") assembly(1);
else if(part=="frame") color(frame_color) frame();
else if(part=="surface") translate([-30,-30,-39]) surface_module();
else if(part=="panel_pv") translate([0,tab_depth,0]) panel("pv");
else if(part=="panel_pt") translate([0,tab_depth,0]) panel("pt");
else if(part=="panel_vt") panel("vt");
else if(part=="stand") stand();
else if(part=="fit_coupon") fit_coupon();
else if(part=="interference") interference();
else if(part=="print_layout") {
  // 仅检查分件全貌，约500mm宽，不能作为单盘直接打印。
  frame();
  translate([165,0,0]) panel("pv");
  translate([310,0,0]) panel("pt");
  translate([165,150,0]) panel("vt");
  translate([310,150,-39]) surface_module();
  translate([0,165,0]) stand();
  translate([40,165,0]) stand();
  translate([0,220,0]) fit_coupon();
} else assert(false,str("Unknown part: ",part));

use std::error::Error;
use std::fs::File;
use csv::ReaderBuilder;
use std::time::Duration;

use meshcat::types::*;
use nalgebra::Isometry3;

use crate::math::{Vector3, Quaternion};
use crate::pololu_model::PololuState;

pub fn visualization_meshcat_obj(start: usize, end: usize) -> Result<(), Box<dyn Error>> {

    // open csv flight data file
    // let file = File::open("data/real_flight_data.csv")?;
    let file1 = File::open("output_1.csv")?;
    let file2 = File::open("output_2.csv")?;

    // create csv file reader
    let mut rdr1 = ReaderBuilder::new()
        .delimiter(b',')
        .from_reader(file1);

    let mut rdr2 = ReaderBuilder::new()
        .delimiter(b',')
        .from_reader(file2);

    // let mut timestamps: Vec<f32> = Vec::new();
    let mut states_1: Vec<PololuState> = Vec::new();
    let mut states_2: Vec<PololuState> = Vec::new();
    let mut ts: Vec<f32> = Vec::new();

    for result in rdr1.records() {
        let data = result?;

        let t: f32 = data[0].parse()?;
        ts.push(t);

        let state = PololuState {
            p: Vector3::new(data[1].parse()?, data[2].parse()?, data[3].parse()?),
            v: Vector3::new(data[4].parse()?, data[5].parse()?, data[6].parse()?),
            q: Quaternion::new(data[7].parse()?, data[8].parse()?, data[9].parse()?, data[10].parse()?),
            euler: Vector3 { x: data[11].parse()?, y: data[12].parse()?, z: data[13].parse()? },
            q_dot: Vector3::new(data[14].parse()?, data[15].parse()?, data[16].parse()?),
        };
        states_1.push(state);
    }
    for result in rdr2.records() {
        let data = result?;

        let state = PololuState {
            p: Vector3::new(data[1].parse()?, data[2].parse()?, data[3].parse()?),
            v: Vector3::new(data[4].parse()?, data[5].parse()?, data[6].parse()?),
            q: Quaternion::new(data[7].parse()?, data[8].parse()?, data[9].parse()?, data[10].parse()?),
            euler: Vector3 { x: data[11].parse()?, y: data[12].parse()?, z: data[13].parse()? },
            q_dot: Vector3::new(data[14].parse()?, data[15].parse()?, data[16].parse()?),
        };
        states_2.push(state);
    }


    let meshcat: Meshcat = Meshcat::new("tcp://127.0.0.1:6000");

    // meshcat.set_object(
    //     "/pololu",
    //     LumpedObject::builder()
    //         .geometries(vec![Geometry::new(mesh_utils::load_mesh(
    //             "obj/3pi-2040-robot-assembled-skirt.obj",
    //         )?)])
    //         .object(Object::new(
    //             Isometry3::from_parts(
    //                 nalgebra::Translation3::new(0.0, 0.0, 0.0),
    //                 nalgebra::UnitQuaternion::from_euler_angles(0.0, 0.0, 0.0),
    //             ),
    //             ObjectType::Mesh,
    //         ))
    //         .material(Material::builder().color(0xffa500).build())
    //         .build(),
    // )?;

    let motor_radius_top = 0.097 * 0.5;
    let motor_radius_bottom = 0.097 * 0.5;
    let motor_height = 0.04;

    meshcat.set_object(
        "/pololu1",
        LumpedObject::builder()
        .geometries(vec![Geometry::new(GeometryType::Cylinder { 
            radius_top: motor_radius_top, 
            radius_bottom: motor_radius_bottom, 
            height: motor_height, 
            radial_segments: 32, 
            height_segments: 1, 
            theta_start: 0.0, 
            theta_length: 2.0 * std::f64::consts::PI
        })])
        .object(Object::new(
            Isometry3::from_parts(
                nalgebra::Translation3::new(0.0, 0.0, 0.0),
                nalgebra::UnitQuaternion::from_euler_angles(0.0, 0.0, 0.0),
            ),
            ObjectType::Mesh,
        ))
        .material(Material::builder().color(0xff0000).build())
        .build(),
    )?;
    
    meshcat.set_object(
        "/pololu2",
        LumpedObject::builder()
        .geometries(vec![Geometry::new(GeometryType::Cylinder { 
            radius_top: motor_radius_top, 
            radius_bottom: motor_radius_bottom, 
            height: motor_height, 
            radial_segments: 32, 
            height_segments: 1, 
            theta_start: 0.0, 
            theta_length: 2.0 * std::f64::consts::PI
        })])
        .object(Object::new(
            Isometry3::from_parts(
                nalgebra::Translation3::new(0.0, 0.0, 0.0),
                nalgebra::UnitQuaternion::from_euler_angles(0.0, 0.0, 0.0),
            ),
            ObjectType::Mesh,
        ))
        .material(Material::builder().color(0xff0000).build())
        .build(),
    )?;



    let sim_start: usize = start;
    let sim_end: usize = end;

    for i in sim_start..sim_end {
        print!("test");
        meshcat.set_transform(
            "/pololu1",
            Isometry3::from_parts(
                nalgebra::Translation3::new(states_1[i].p.x.into(), states_1[i].p.y.into(), states_1[i].p.z.into()),
                // nalgebra::UnitQuaternion::from_euler_angles(states[i].euler.x.into(), states[i].euler.y.into(), states[i].euler.z.into()),
                nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(states_1[i].q.qw.into(), states_1[i].q.qx.into(), states_1[i].q.qy.into(), states_1[i].q.qz.into())),
            ),
        )?;

        meshcat.set_transform(
            "/pololu2",
            Isometry3::from_parts(
                nalgebra::Translation3::new(states_2[i].p.x.into(), states_2[i].p.y.into(), states_2[i].p.z.into()),
                // nalgebra::UnitQuaternion::from_euler_angles(states[i].euler.x.into(), states[i].euler.y.into(), states[i].euler.z.into()),
                nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(states_2[i].q.qw.into(), states_2[i].q.qx.into(), states_2[i].q.qy.into(), states_2[i].q.qz.into())),
            ),
        )?;


        std::thread::sleep(Duration::from_millis(25));
    }

    Ok(())
}

use anyhow::{Context, Result};
use std::path::Path;

pub fn diagnose_obj<P: AsRef<Path>>(path: P) -> Result<()> {
    // 先看原始文本是否含 `v `
    let text = std::fs::read_to_string(path.as_ref())
        .with_context(|| format!("读取文本失败：{}", path.as_ref().display()))?;
    let has_v = text.lines().any(|l| l.trim_start().starts_with("v "));
    if !has_v {
        let preview: String = text.chars().take(200).collect();
        println!("⚠️ 文件里没有任何 `v ` 顶点行。预览前 200 字符：\n{}", preview);
        println!("👉 请确认：路径是否正确？是否读取到 HTML/日志/空文件？是否是 .obj.gz 压缩文件？");
        return Ok(());
    }

    // 用 tobj 解析几何
    let (models, _mats) = tobj::load_obj(
        path.as_ref(),
        &tobj::LoadOptions {
            triangulate: true,
            single_index: true,
            ..Default::default()
        },
    ).with_context(|| "tobj 解析失败（可能是格式异常或压缩文件）")?;

    let mut vcount = 0usize;
    let mut min = [f32::INFINITY; 3];
    let mut max = [f32::NEG_INFINITY; 3];

    for m in &models {
        let pos = &m.mesh.positions; // [x0,y0,z0,x1,y1,z1,...]
        vcount += pos.len() / 3;
        for xyz in pos.chunks_exact(3) {
            let (x,y,z) = (xyz[0], xyz[1], xyz[2]);
            min[0] = min[0].min(x); max[0] = max[0].max(x);
            min[1] = min[1].min(y); max[1] = max[1].max(y);
            min[2] = min[2].min(z); max[2] = max[2].max(z);
        }
    }

    if vcount == 0 {
        println!("⚠️ tobj 解析到的顶点数为 0。可能：\n\
                 - 文件并非三角网格（或完全没有几何数据）\n\
                 - 文件损坏/空；或其实是压缩文件\n\
                 - 使用了不常见语法，解析器没读到\n\
                 建议：用 quick_probe 确认是否真的有 `v ` 行；或在 Blender/MeshLab 打开看一下。");
        return Ok(());
    }

    let ext = [max[0]-min[0], max[1]-min[1], max[2]-min[2]];
    let longest = ext[0].max(ext[1]).max(ext[2]);

    println!("Vertices: {vcount}");
    println!("AABB min = {:?}, max = {:?}", min, max);
    println!("Extent  = {:?} (longest = {longest})", ext);

    if longest > 5.0 {
        println!("⚠️ 尺寸看起来像毫米导出（当米读取）。建议 scale = 0.001（mm→m）。");
    } else if longest < 0.001 {
        println!("⚠️ 尺寸非常小，可能做了 m→mm 的反向缩放。可尝试 scale = 1000.0。");
    } else {
        println!("✅ 尺寸大致在米量级。");
    }
    Ok(())
}
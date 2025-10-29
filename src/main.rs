use core::panic;
use std::error::Error;
use std::fs::File;
use csv::Writer;
use std::io::Write;

use pololu_simulator::{
    load_json::load_traj_json, math::{ Quaternion, Vector3}, pololu_bezier_curve_gen::{Point, TrajPoint}, pololu_model::{Pololu, PololuAction, PololuState}, pololu_viz::visualization_meshcat_obj
};

fn main() -> Result<(), Box<dyn Error>> {
    let path = "output.txt";
    let mut file_out = File::create(path).ok().unwrap();

    let path_vis_1 = "output_1.csv";
    let file_vis_1 = File::create(path_vis_1)?;
    let mut wtr_vis_1 = Writer::from_writer(file_vis_1);

    let path_vis_2 = "output_2.csv";
    let file_vis_2 = File::create(path_vis_2)?;
    let mut wtr_vis_2 = Writer::from_writer(file_vis_2);

    let traj_1 = load_traj_json("traj/line_path_1.json")?;
    let traj_2 = load_traj_json("traj/line_path_2.json")?;

    //println!("cost: {}", traj_1.cost);
    println!("num_states: {}", traj_1.num_states);
    println!("first state: {:?}", traj_1.states[1]);

    let mut pololu_1 = Pololu::new(
        0.1,            // dt
        0.0842,          // wheel_base L
        0.016,           // wheel_radius r
        PololuState {
            p: Vector3 {x:0.0,y:-1.0,z:0.0},
            v: Vector3 {x:0.0,y:0.0,z:0.0},
            q: Quaternion { qw:0.0, qx:0.0, qy:0.0, qz:1.0 },
            euler: Vector3 {x:0.0,y:0.0,z:0.0},
            q_dot: Vector3 {x:0.0,y:0.0,z:0.0},
        },
        // 8.5, 12.0, 5.0,  // kx, ky, ktheta
        10.0, 15.0, 5.0,
        -240.855, 240.855, // ul_min, ul_max
        -240.855, 240.855, // ur_min, ur_max
        1.0,
    );
    println!("{:?}", pololu_1);

    let mut pololu_2 = Pololu::new(
        0.1,            // dt
        0.0842,          // wheel_base L
        0.016,           // wheel_radius r
        PololuState {
            p: Vector3 {x:0.0,y:1.0,z:0.0},
            v: Vector3 {x:0.0,y:0.0,z:0.0},
            q: Quaternion { qw:0.0, qx:0.0, qy:0.0, qz:1.0 },
            euler: Vector3 {x:0.0,y:0.0,z:0.0},
            q_dot: Vector3 {x:0.0,y:0.0,z:0.0},
        },
        // 8.5, 12.0, 5.0,  // kx, ky, ktheta
        10.0, 15.0, 5.0,
        -240.855, 240.855, // ul_min, ul_max
        -240.855, 240.855, // ur_min, ur_max
        1.0,
    );
    println!("{:?}", pololu_2);

    let sim_start: usize = 0;
    let mut sim_end: usize = traj_1.num_actions;
    let mode: i8 = 0;

    /*let p0 = Point { x: 0.0, y: 0.0 };
    let p1 = Point { x: 0.3, y: 0.4 };
    let p2 = Point { x: 0.6, y: 0.4 };
    let p3 = Point { x: 1.7, y: 0.6 };
    let total_time = 5.0;
    let mut ref_point: TrajPoint = pololu_1.bezier_trajectory(p0, p1, p2, p3, 0.0, total_time);
    if mode == 4 || mode == 5 {
        sim_end = 100
    }
    */

    for i in sim_start..sim_end {
        println!("States: {:?} {:?}", pololu_1.state, pololu_2.state);
        let rel_pos_x = pololu_1.state.p.x - pololu_2.state.p.x;
        let rel_pos_y = pololu_1.state.p.y - pololu_2.state.p.y;

        let fake_rel_vel_x = 0.0;
        let fake_rel_vel_y = 0.4;

        let rel_vel_x = pololu_1.state.v.x - pololu_2.state.v.x;
        let rel_vel_y = pololu_1.state.v.y - pololu_2.state.v.y;

        let action_input_1: PololuAction = pololu_1.nonlinear_controller(
            traj_1.states[i][0], 
            traj_1.states[i][1], 
            traj_1.states[i][2], 
            traj_1.actions[i][0], 
            traj_1.actions[i][1]
        );

        let action_input_2: PololuAction = pololu_2.nonlinear_controller(
            traj_2.states[i][0], 
            traj_2.states[i][1], 
            traj_2.states[i][2], 
            traj_2.actions[i][0], 
            traj_2.actions[i][1]
        );

        // virtual obstacle at 0.1,0
        let safe_action_1: PololuAction = pololu_1.emergency_breaking_controller(
            action_input_1,
            rel_pos_x,
            rel_pos_y,
            fake_rel_vel_x,
            fake_rel_vel_y
        );

        let safe_action_2: PololuAction = pololu_2.emergency_breaking_controller(
            action_input_2,
            -rel_pos_x,
            -rel_pos_y,
            -fake_rel_vel_x,
            -fake_rel_vel_y 
        );


        pololu_1.step_euler_vel(safe_action_1);
        pololu_2.step_euler_vel(safe_action_2);

        /*if mode == 0 {
            let action_input: PololuAction = pololu_1.nonlinear_controller(
                traj.states[i][0], 
                traj.states[i][1], 
                traj.states[i][2], 
                traj.actions[i][0], 
                traj.actions[i][1]
            );
            pololu_1.step_euler_vel(action_input);
        }
        else if mode == 1 {
            let action_input: PololuAction = pololu_1.nonlinear_controller(
                traj.states[i][0], 
                traj.states[i][1], 
                traj.states[i][2], 
                traj.actions[i][0], 
                traj.actions[i][1]
            );
            pololu_1.step_rk4_vel(action_input);
        }
        else if mode == 2 {
            let action_input: PololuAction = pololu_1.nonlinear_controller_qp(
                traj.states[i][0], 
                traj.states[i][1], 
                traj.states[i][2], 
                traj.actions[i][0], 
                traj.actions[i][1]
            );
            pololu_1.step_diffdrive(action_input);
        }
        else if mode == 3 {
            let action_input: PololuAction = pololu_1.nonlinear_controller_qp_close_form(
                traj.states[i][0], 
                traj.states[i][1], 
                traj.states[i][2], 
                traj.actions[i][0], 
                traj.actions[i][1],
                1.0,
            );
            pololu_1.step_diffdrive(action_input);
        }
        else if mode == 4 {
            let t = i as f32 * total_time / 100.0;
            ref_point = pololu_1.bezier_trajectory(p0, p1, p2, p3, t, total_time);
            let action_input: PololuAction = pololu_1.nonlinear_controller_qp_close_form(
                ref_point.x,
                ref_point.y,
                ref_point.theta,
                ref_point.v,
                ref_point.w,
                0.2,
            );
            pololu_1.step_diffdrive(action_input);
        }
        else if mode == 5 {
            let t = i as f32 * total_time / 100.0;
            ref_point = pololu_1.bezier_trajectory(p0, p1, p2, p3, t, total_time);
            let action_input: PololuAction = pololu_1.nonlinear_controller_micro_qp(
                ref_point.x,
                ref_point.y,
                ref_point.theta,
                ref_point.v,
                ref_point.w,
            );
            pololu_1.step_diffdrive(action_input);
        }
        else if mode == 6 {
            let action_input: PololuAction = pololu_1.nonlinear_controller_micro_qp(
                traj.states[i][0], 
                traj.states[i][1], 
                traj.states[i][2], 
                traj.actions[i][0], 
                traj.actions[i][1],
            );
            pololu_1.step_diffdrive(action_input);
        }
        else if mode == 7 {
            let action_input: PololuAction = pololu_1.nonlinear_controller_micro_qp_ipm(
                traj.states[i][0], 
                traj.states[i][1], 
                traj.states[i][2], 
                traj.actions[i][0], 
                traj.actions[i][1],
            );
            pololu_1.step_diffdrive(action_input);
        }
        else {
            println!("No specific propagation method!!!!!");
            break;
        }
        */


        /*if mode == 4 || mode == 5 {
            _ = writeln!(file_out, "{:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}",
                pololu_1.state.p.x, pololu_1.state.p.y, pololu_1.state.p.z,
                ref_point.x, ref_point.y, 0.0,
                pololu_1.state.v.x, pololu_1.state.v.y, pololu_1.state.v.z,
                0.0, 0.0, 0.0,
                pololu_1.state.q.qw, pololu_1.state.q.qx, pololu_1.state.q.qy, pololu_1.state.q.qz,
                pololu_1.state.q_dot.x, pololu_1.state.q_dot.y, pololu_1.state.q_dot.z,       
            );
        } */
        if true {
            _ = writeln!(file_out, "{:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}",
                pololu_1.state.p.x, pololu_1.state.p.y, pololu_1.state.p.z,
                traj_1.states[i][0], traj_1.states[i][1], 0.0,
                pololu_1.state.v.x, pololu_1.state.v.y, pololu_1.state.v.z,
                0.0, 0.0, 0.0,
                pololu_1.state.q.qw, pololu_1.state.q.qx, pololu_1.state.q.qy, pololu_1.state.q.qz,
                pololu_1.state.q_dot.x, pololu_1.state.q_dot.y, pololu_1.state.q_dot.z,       
            );
        }

        wtr_vis_1.write_record(&[
            (pololu_1.dt * (i as f32)).to_string(),
            pololu_1.state.p.x.to_string(), pololu_1.state.p.y.to_string(), pololu_1.state.p.z.to_string(),
            pololu_1.state.v.x.to_string(), pololu_1.state.v.y.to_string(), pololu_1.state.v.z.to_string(),
            pololu_1.state.q.qw.to_string(), pololu_1.state.q.qx.to_string(), pololu_1.state.q.qy.to_string(), pololu_1.state.q.qz.to_string(),
            pololu_1.state.euler.x.to_string(), pololu_1.state.euler.y.to_string(), pololu_1.state.euler.z.to_string(),
            pololu_1.state.q_dot.x.to_string(), pololu_1.state.q_dot.y.to_string(), pololu_1.state.q_dot.z.to_string()
        ])?;
        wtr_vis_2.write_record(&[
            (pololu_2.dt * (i as f32)).to_string(),
            pololu_2.state.p.x.to_string(), pololu_2.state.p.y.to_string(), pololu_2.state.p.z.to_string(),
            pololu_2.state.v.x.to_string(), pololu_2.state.v.y.to_string(), pololu_2.state.v.z.to_string(),
            pololu_2.state.q.qw.to_string(), pololu_2.state.q.qx.to_string(), pololu_2.state.q.qy.to_string(), pololu_2.state.q.qz.to_string(),
            pololu_2.state.euler.x.to_string(), pololu_2.state.euler.y.to_string(), pololu_2.state.euler.z.to_string(),
            pololu_2.state.q_dot.x.to_string(), pololu_2.state.q_dot.y.to_string(), pololu_2.state.q_dot.z.to_string()
        ])?;


        wtr_vis_1.flush()?;
        wtr_vis_2.flush()?;
    }
//panic!("Finished simulation!");
    // //_ = diagnose_obj("output.csv");
    print!("exiting state writing");
    _ = visualization_meshcat_obj(sim_start, sim_end-1);

    Ok(())
}

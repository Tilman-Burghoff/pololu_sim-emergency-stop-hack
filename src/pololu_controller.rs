use crate::pololu_model::{PololuAction, Pololu};
use crate::math::{wrap_to_pi, Vector2};
use libm::{ sinf, cosf };
use nalgebra::clamp;

use crate::math::SO2;
use simple_qp::{constraint};
use simple_qp::problem_variables::ProblemVariables;
use simple_qp::solver::clarabel_solver::ClarabelSolver;
use simple_qp::solver::Solver;

use micro_qp::types::VecN;

impl Pololu {
    pub fn nonlinear_controller(&mut self, x_d: f32, y_d: f32, theta_d: f32, v_d: f32, om_d: f32) -> PololuAction {
        let dx = x_d - self.state.p.x;
        let dy = y_d - self.state.p.y;
        let x_error = dx * cosf(self.state.euler.z) + dy * sinf(self.state.euler.z);
        let y_error = -dx * sinf(self.state.euler.z) + dy * cosf(self.state.euler.z);
        let delta_theta = wrap_to_pi(theta_d - self.state.euler.z);

        let v_ctrl = v_d * cosf(delta_theta) + self.kx * x_error;
        let omega_ctrl = om_d + v_d * (self.ky * y_error + self.ktheta * sinf(delta_theta)) + self.ktheta * delta_theta;

        let action = Vector2::new(v_ctrl, omega_ctrl);

        PololuAction { u: action }
    }

    pub fn obstacle_avoidance_controller(&mut self, nominal_action: PololuAction, rel_pos_x: f32, rel_pos_y: f32, rel_v_x: f32, rel_v_y: f32, dt: f32, k_y: f32) -> PololuAction {
        let dist = (rel_pos_x.powi(2) + rel_pos_y.powi(2)).sqrt();
        let normalized_rel_pos_x = rel_pos_x / dist;
        let normalized_rel_pos_y = rel_pos_y / dist;
        let rel_vel_normal = (rel_pos_x * rel_v_x + rel_pos_y * rel_v_y);

        let safe_distance = 1.0; // meters

        if rel_vel_normal > 0.0 {
            // not moving towards obstacle
            return PololuAction { u: nominal_action.u };
        }

        if dist > safe_distance {
            // safe distance
            return PololuAction { u: nominal_action.u };
        }

        let force_x = self.state.v.x * normalized_rel_pos_x / dist; // -1 rel_vel * (p_obst.x - p_ego.x) / dist^2
        let force_y = self.state.v.y * normalized_rel_pos_y / dist;

        let force_ego_x = cosf(-self.state.euler.z) * force_x + sinf(-self.state.euler.z) * force_y;
        let force_ego_y = -sinf(-self.state.euler.z) * force_x + cosf(-self.state.euler.z) * force_y;

        let v_nom = nominal_action.u.x;
        let omega_nom = nominal_action.u.y;

        let v_ctrl = v_nom + force_ego_x * dt;
        let omega_ctrl = omega_nom + force_ego_y * dt * k_y;

        let action = Vector2::new(v_ctrl, omega_ctrl);
        PololuAction { u: action }
    }

    pub fn emergency_breaking_controller(&mut self, nominal_action: PololuAction, rel_pos_x: f32, rel_pos_y: f32, rel_v_x: f32, rel_v_y: f32) -> PololuAction {
        
        let dist = (rel_pos_x.powi(2) + rel_pos_y.powi(2)).sqrt();
        let rel_vel_normal = (rel_pos_x * rel_v_x + rel_pos_y * rel_v_y) / dist;

        if rel_vel_normal < 0.0 {
            // polulus moving towards each other
            let max_breaking = 1.0;
            let min_dist = 0.2;
            let breaking_distance = (rel_vel_normal.powi(2)) / (4.0 * max_breaking);
            if dist < breaking_distance + min_dist {
                // need to brake
                let u = Vector2::new(0.0, 0.0);
                return PololuAction { u };
            }
        }
        PololuAction { u: nominal_action.u }
    }

    pub fn nonlinear_controller_qp(&mut self, x_d: f32, y_d: f32, theta_d: f32, v_d: f32, om_d: f32) -> PololuAction {
        let dx = x_d - self.state.p.x;
        let dy = y_d - self.state.p.y;
        let x_error = dx * cosf(self.state.euler.z) + dy * sinf(self.state.euler.z);
        let y_error = -dx * sinf(self.state.euler.z) + dy * cosf(self.state.euler.z);
        let delta_theta: f32 = SO2::error(SO2::new(theta_d), SO2::new(self.state.euler.z));

        let v_ctrl = v_d * cosf(delta_theta) + self.kx * x_error;
        let omega_ctrl = om_d + v_d * (self.ky * y_error + self.ktheta * sinf(delta_theta)) + self.ktheta * delta_theta;

        let mut problem = ProblemVariables::default();
        let qp_v = problem.add_variable(None, None);
        let qp_w = problem.add_variable(None, None);
        let qp_ur = problem.add_variable(Some(self.ur_min as f64), Some(self.ur_max as f64));
        let qp_ul = problem.add_variable(Some(self.ul_min as f64), Some(self.ul_max as f64));

        let objective = (qp_w - omega_ctrl).square() + 0.005 * (qp_v - v_ctrl).square();

        let constraints = vec![
            constraint!(qp_ur == (2.0 * qp_v + (self.wheel_base as f64) * qp_w) / (2.0 * self.wheel_radius)),
            constraint!(qp_ul == (2.0 * qp_v - (self.wheel_base as f64) * qp_w) / (2.0 * self.wheel_radius)),
        ];

        let solver = ClarabelSolver::default();
        let res = solver.solve(problem, objective, constraints).expect("Solver error");

        let ur_solution: f32 = res.value(qp_ur) as f32;
        let ul_solution: f32 = res.value(qp_ul) as f32;
        let ur = ur_solution;
        let ul = ul_solution;

        dbg!(ur, ul);

        let action = Vector2::new(ur, ul);

        PololuAction { u: action }
    }

    pub fn nonlinear_controller_qp_close_form(&mut self, x_d: f32, y_d: f32, theta_d: f32, v_d: f32, om_d: f32, lambda: f32) -> PololuAction {
        let dx = x_d - self.state.p.x;
        let dy = y_d - self.state.p.y;
        let x_error = dx * cosf(self.state.euler.z) + dy * sinf(self.state.euler.z);
        let y_error = -dx * sinf(self.state.euler.z) + dy * cosf(self.state.euler.z);
        let delta_theta: f32 = SO2::error(SO2::new(theta_d), SO2::new(self.state.euler.z));
        
        let mut v0 = v_d * cosf(delta_theta) + self.kx * x_error;
        let w0 = om_d + v_d * (self.ky * y_error + self.ktheta * sinf(delta_theta)) + self.ktheta * delta_theta;

        v0 = v0 * lambda.sqrt();

        let s_min = self.ur_min + self.ul_min;
        let s_max = self.ur_max + self.ul_max;
        let d_min = self.ur_min - self.ul_max;
        let d_max = self.ur_max - self.ul_min;

        let s_star = (2.0 / self.wheel_radius) * v0;
        let d_star = (self.wheel_base / self.wheel_radius) * w0;
        let mut s = clamp(s_star, s_min, s_max);
        let d = clamp(d_star, d_min, d_max);

        s = s / lambda.sqrt();

        let ur = 0.5 * (s + d);
        let ul = 0.5 * (s - d);
        let action = Vector2::new(ur, ul);

        PololuAction { u: action }
    }


    pub fn nonlinear_controller_micro_qp(&mut self, x_d: f32, y_d: f32, theta_d: f32, v_d: f32, om_d: f32) -> PololuAction {
        let dx = x_d - self.state.p.x;
        let dy = y_d - self.state.p.y;
        let x_error = dx * cosf(self.state.euler.z) + dy * sinf(self.state.euler.z);
        let y_error = -dx * sinf(self.state.euler.z) + dy * cosf(self.state.euler.z);
        let delta_theta: f32 = SO2::error(SO2::new(theta_d), SO2::new(self.state.euler.z));

        let v_ctrl = v_d * cosf(delta_theta) + self.kx * x_error;
        let omega_ctrl = om_d + v_d * (self.ky * y_error + self.ktheta * sinf(delta_theta)) + self.ktheta * delta_theta;

        let solver = self.qp_solver.as_mut().unwrap();
        // let H = self.qp_H.as_ref().unwrap();
        // let A = self.qp_A.as_ref().unwrap();

        // construct f、l、u for current loop
        // f = -2 ( ω0 a + λ v0 b ), where a=[r/L, -r/L], b=[r/2, r/2]
        let r = self.wheel_radius;
        let L = self.wheel_base;
        let a = [r / L, -r / L];
        let b = [r * 0.5, r * 0.5];

        let mut f = VecN::<2>::zero();
        for i in 0..2 {
            f.data[i] = -2.0 * (omega_ctrl * a[i] + self.lambda_eff * v_ctrl * b[i]);
        }

        let mut l = VecN::<2>::zero();
        let mut u = VecN::<2>::zero();
        l.data = [self.ur_min, self.ul_min];
        u.data = [self.ur_max, self.ul_max];

        let (x, _iters) = solver.solve(&f, &l, &u);
        let ur = x.data[0];
        let ul = x.data[1];

        PololuAction { u: Vector2::new(ur, ul) }
    }

    pub fn nonlinear_controller_micro_qp_ipm(&mut self, x_d: f32, y_d: f32, theta_d: f32, v_d: f32, om_d: f32) -> PololuAction {
        let dx = x_d - self.state.p.x;
        let dy = y_d - self.state.p.y;
        let x_error = dx * cosf(self.state.euler.z) + dy * sinf(self.state.euler.z);
        let y_error = -dx * sinf(self.state.euler.z) + dy * cosf(self.state.euler.z);
        let delta_theta: f32 = SO2::error(SO2::new(theta_d), SO2::new(self.state.euler.z));

        let v_ctrl = v_d * cosf(delta_theta) + self.kx * x_error;
        let omega_ctrl = om_d + v_d * (self.ky * y_error + self.ktheta * sinf(delta_theta)) + self.ktheta * delta_theta;

        let solver = self.qp_solver_ipm.as_mut().unwrap();
        // let H = self.qp_H.as_ref().unwrap();
        // let A = self.qp_A.as_ref().unwrap();

        // construct f、l、u for current loop
        // f = -2 ( ω0 a + λ v0 b ), where a=[r/L, -r/L], b=[r/2, r/2]
        let r = self.wheel_radius;
        let L = self.wheel_base;
        let a = [r / L, -r / L];
        let b = [r * 0.5, r * 0.5];

        let mut f = VecN::<2>::zero();
        for i in 0..2 {
            f.data[i] = -2.0 * (omega_ctrl * a[i] + self.lambda_eff * v_ctrl * b[i]);
        }

        let mut l = VecN::<2>::zero();
        let mut u = VecN::<2>::zero();
        l.data = [self.ur_min, self.ul_min];
        u.data = [self.ur_max, self.ul_max];

        let (x, _iters) = solver.solve(&f, &l, &u);
        let ur = x.data[0];
        let ul = x.data[1];

        PololuAction { u: Vector2::new(ur, ul) }
    }
}

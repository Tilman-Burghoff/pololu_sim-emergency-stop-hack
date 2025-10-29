use crate::math::{Vector2, Vector3, Quaternion, wrap_to_pi};
use libm::{cosf, sinf};
use micro_qp::types::{MatMN};
use micro_qp::admm::{AdmmSettings, AdmmSolver};
use micro_qp::ipm::{IpmSolver};

/************************************************
* Configuration Space
* Format:
* p(position): Vector3 <x, y, z>
* v(velocity): Vector3 <vx, vy, vz>
* q(angle): UnitQuaternion <qw, qx, qy, qz>
* euler(angle): <Roll, Pitch, Yaw>
* q_dot(angular velocity): Vector3 <wx, wy, wz>
************************************************/
#[derive(Debug, Clone, Copy)]
pub struct PololuState {
    pub p: Vector3,
    pub v: Vector3,
    pub q: Quaternion,
    pub euler: Vector3,
    pub q_dot: Vector3,
}

/************************************************
* Action Space
* Format: Vector2 <v, omega>/<accel, wz>.
************************************************/
#[derive(Debug, Clone, Copy)]
pub struct PololuAction {
    pub u: Vector2,
}

#[derive(Debug)]
pub struct Pololu {
    pub dt: f32,
    pub wheel_base: f32,
    pub wheel_radius: f32,
    pub state: PololuState,
    pub kx: f32,
    pub ky: f32,
    pub ktheta: f32,
    pub ul_max: f32,
    pub ul_min: f32,
    pub ur_max: f32,
    pub ur_min: f32,

    // micro_qp Solver
    pub qp_solver: Option<AdmmSolver<2, 2>>,
    pub qp_solver_ipm: Option<IpmSolver<2,2, 4>>,
    pub qp_H: Option<MatMN<2, 2>>,
    pub qp_A: Option<MatMN<2, 2>>,

    pub lambda_eff: f32,
}

#[derive(Clone, Copy)]
struct DerivAccel {
    p: Vector3,
    v: Vector3,
    euler: Vector3,
    q_dot: Vector3,
}

#[derive(Clone, Copy)]
struct DerivVel {
    p: Vector3,
    euler: Vector3,
}


impl Pololu {
    pub fn new(
        dt: f32, 
        wheel_base: f32, 
        wheel_radius: f32, 
        state: PololuState, 
        kx: f32, ky: f32, ktheta: f32, 
        ul_min: f32, ul_max: f32, 
        ur_min: f32, ur_max: f32,
        lambda_user: f32
    ) -> Self {
        let lambda_eff = lambda_user * 4.0 / (wheel_base * wheel_base);

        // pre construct H and A
        let (H, A) = Self::build_H_A(wheel_radius, wheel_base, lambda_eff);

        // prepare solver
        let mut solver = AdmmSolver::<2, 2>::new();
        solver.settings = AdmmSettings {
            rho: 0.01, eps_pri: 1e-7, eps_dual: 1e-7, max_iter: 300, sigma: 1e-9,
            mu: 10.0, tau_inc: 2.0, tau_dec: 2.0, rho_min: 1e-6, rho_max: 1e6, adapt_interval: 25,
        };
        assert!(solver.prepare(&H, &A));

        let mut solver_ipm = IpmSolver::<2, 2, 4>::new();
        assert!(solver_ipm.prepare(&H, &A));

        Self {
            dt,
            wheel_base,
            wheel_radius,
            state,
            kx, ky, ktheta,
            ul_max, ul_min, ur_max, ur_min,
            qp_solver: Some(solver),
            qp_solver_ipm: Some(solver_ipm),
            qp_H: Some(H),
            qp_A: Some(A),
            lambda_eff: lambda_eff,
        }
    }

    #[inline]
    fn build_H_A(r: f32, L: f32, lambda: f32) -> (MatMN<2, 2>, MatMN<2, 2>) {
        // a = [ r/L, -r/L ], b = [ r/2, r/2 ]
        let a0 = r / L;
        let a1 = -r / L;
        let b0 = r * 0.5;
        let b1 = r * 0.5;

        // H = 2(aa^T + lambd*bb^T)
        let mut H = MatMN::<2, 2>::zero();
        let aa = [[a0*a0, a0*a1], [a1*a0, a1*a1]];
        let bb = [[b0*b0, b0*b1], [b1*b0, b1*b1]];
        for i in 0..2 {
            for j in 0..2 {
                H.set(i, j, 2.0*(aa[i][j] + lambda*bb[i][j]));
            }
        }

        // A = I (box constraints)
        let mut A = MatMN::<2, 2>::zero();
        A.set(0, 0, 1.0);
        A. set(1, 1, 1.0);

        (H, A)
    }

    /* ===== Euler Integration (action: acceleration) ===== */
    pub fn step_euler_accel(&mut self, action: PololuAction) {
        let a_v = action.u.x;
        let a_omega = action.u.y;

        let yaw   = self.state.euler.z;
        let v_x   = self.state.v.x;
        let v_y   = self.state.v.y;
        let omega = self.state.q_dot.z;

        // Position
        self.state.p.x += self.dt * v_x;
        self.state.p.y += self.dt * v_y;

        // Linear Magnitude
        let v_mag_new = (v_x.powi(2) + v_y.powi(2)).sqrt() + self.dt * a_v;
        self.state.v.x = v_mag_new * cosf(yaw);
        self.state.v.y = v_mag_new * sinf(yaw);
        self.state.v.z = 0.0;

        // yaw & angular velocity
        self.state.euler.z = wrap_to_pi(self.state.euler.z + self.dt * omega);
        self.state.q_dot.x = 0.0;
        self.state.q_dot.y = 0.0;
        self.state.q_dot.z += self.dt * a_omega;

        // Quaternion mapping (just in case)
        self.state.q = Quaternion::from_euler_angles(0.0, 0.0, self.state.euler.z);
    }


    /* ===== Euler Integration (action: velocity) ===== */
    pub fn step_euler_vel(&mut self, action: PololuAction) {
        let v = action.u.x;
        let omega = action.u.y;
        let yaw = self.state.euler.z;

        // Position
        self.state.p.x += self.dt * v * cosf(yaw);
        self.state.p.y += self.dt * v * sinf(yaw);

        // First order integration
        self.state.v.x = v * cosf(yaw);
        self.state.v.y = v * sinf(yaw);
        self.state.v.z = 0.0;

        // yaw & omega integration
        self.state.euler.z = wrap_to_pi(self.state.euler.z + self.dt * omega);
        self.state.q_dot.x = 0.0;
        self.state.q_dot.y = 0.0;
        self.state.q_dot.z = omega;

        // Quaternion mapping (just in case)
        self.state.q = Quaternion::from_euler_angles(0.0, 0.0, self.state.euler.z);
    }


    /* ===== Rk4 Integration (action: acceleration) ===== */
    pub fn step_rk4_accel(&mut self, action: PololuAction) {
        let a_v = action.u.x;
        let a_omega = action.u.y;

        let deriv = |s: &PololuState| -> DerivAccel {
            let yaw = s.euler.z;
            let v_x = s.v.x;
            let v_y = s.v.y;
            DerivAccel {
                p: Vector3::new(v_x, v_y, 0.0),
                v: {
                    let v_mag = (v_x.powi(2) + v_y.powi(2)).sqrt();
                    let v_new = v_mag + a_v;
                    Vector3::new(v_new * cosf(yaw), v_new * sinf(yaw), 0.0)
                },
                euler: Vector3::new(0.0, 0.0, s.q_dot.z),
                q_dot: Vector3::new(0.0, 0.0, a_omega),
            }
        };

        let s0 = self.state.clone();

        let k1 = deriv(&s0);

        let mut s_temp = self.add_state_accel(s0, k1, 0.5);
        let k2 = deriv(&s_temp);

        s_temp = self.add_state_accel(s0, k2, 0.5);
        let k3 = deriv(&s_temp);

        s_temp = self.add_state_accel(s0, k3, 1.0);
        let k4 = deriv(&s_temp);

        // propagate
        self.state.p = s0.p + (self.dt / 6.0) * (k1.p + 2.0 * k2.p + 2.0 * k3.p + k4.p);
        self.state.v = s0.v + (self.dt / 6.0) * (k1.v + 2.0 * k2.v + 2.0 * k3.v + k4.v);
        self.state.euler = s0.euler + (self.dt / 6.0) * (k1.euler + 2.0 * k2.euler + 2.0 * k3.euler + k4.euler);
        self.state.q_dot = s0.q_dot + (self.dt / 6.0) * (k1.q_dot + 2.0 * k2.q_dot + 2.0 * k3.q_dot + k4.q_dot);

        self.state.euler.z = wrap_to_pi(self.state.euler.z);

        // Quaternion mapping (just in case)
        self.state.q = Quaternion::from_euler_angles(0.0, 0.0, self.state.euler.z);
    }

    /* ===== Rk4 Integration (action: velocity) ===== */
    pub fn step_rk4_vel(&mut self, action: PololuAction) {
        let v = action.u.x;
        let omega = action.u.y;

        
        let deriv = |s: &PololuState| -> DerivVel {
            let yaw = s.euler.z;
            DerivVel {
                p: Vector3::new(v * cosf(yaw), v * sinf(yaw), 0.0),
                euler: Vector3::new(0.0, 0.0, omega),
            }
        };

        let s0 = self.state.clone();

        let k1 = deriv(&s0);

        let mut s_temp = self.add_state_vel(s0, k1, 0.5);
        let k2 = deriv(&s_temp);

        s_temp = self.add_state_vel(s0, k2, 0.5);
        let k3 = deriv(&s_temp);

        s_temp = self.add_state_vel(s0, k3, 1.0);
        let k4 = deriv(&s_temp);

        // propagate
        self.state.p = s0.p + (self.dt / 6.0) * (k1.p + 2.0 * k2.p + 2.0 * k3.p + k4.p);
        self.state.euler = s0.euler + (self.dt / 6.0) * (k1.euler + 2.0 * k2.euler + 2.0 * k3.euler + k4.euler);

        // wrap yaw in to [-pi, pi]
        self.state.euler.z = wrap_to_pi(self.state.euler.z);

        // update state
        let yaw = self.state.euler.z;
        self.state.v.x = v * cosf(yaw);
        self.state.v.y = v * sinf(yaw);
        self.state.v.z = 0.0;
        self.state.q_dot = Vector3::new(0.0, 0.0, omega);
        self.state.q = Quaternion::from_euler_angles(0.0, 0.0, yaw);
    }

    // diffdrive
    pub fn step_diffdrive(&mut self, action: PololuAction) {
        let theta = self.state.euler.z;

        let v     = 0.5 * self.wheel_radius * (action.u.x + action.u.y);
        let omega = (self.wheel_radius / self.wheel_base) * (action.u.x - action.u.y);

        self.state.p.x += v * cosf(theta) * self.dt;
        self.state.p.y += v * sinf(theta) * self.dt;

        let theta_new = wrap_to_pi(theta + omega * self.dt);
        self.state.euler.z = theta_new;

        self.state.v.x = v * cosf(theta_new);
        self.state.v.y = v * sinf(theta_new);
        self.state.v.z = 0.0;

        self.state.q_dot.x = 0.0;
        self.state.q_dot.y = 0.0;
        self.state.q_dot.z = omega;
        
        self.state.q = Quaternion::from_euler_angles(0.0, 0.0, theta_new);
    }

    fn add_state_accel(&self, s: PololuState, k: DerivAccel, factor: f32) -> PololuState {
        let mut s_new = s.clone();
        s_new.p = s.p + factor * self.dt * k.p;
        s_new.v = s.v + factor * self.dt * k.v;
        s_new.euler = s.euler + factor * self.dt * k.euler;
        s_new.q_dot = s.q_dot + factor * self.dt * k.q_dot;
        s_new.q = Quaternion::from_euler_angles(0.0, 0.0, s_new.euler.z);
        s_new
    }

    fn add_state_vel(&self, s: PololuState, k: DerivVel, factor: f32) -> PololuState {
        let mut s_new = s.clone();
        s_new.p = s.p + factor * self.dt * k.p;
        s_new.euler = s.euler + factor * self.dt * k.euler;
        s_new.euler.z = wrap_to_pi(s_new.euler.z);
        s_new
    }
}
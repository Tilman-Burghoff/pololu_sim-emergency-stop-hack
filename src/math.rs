use std::ops::{Add, Sub, Mul, Neg};
use std::f32::consts::PI;

/*****************************************************************
 * Quaternion structure definition
 ****************************************************************/
 #[derive(Clone, Copy, Debug)]
 pub struct Quaternion {
    pub qw: f32,
    pub qx: f32,
    pub qy: f32,
    pub qz: f32,
}

impl Quaternion {
    // construction function
    pub fn new(qw: f32, qx: f32, qy: f32, qz: f32) -> Self {
        Quaternion{qw, qx, qy, qz}
    }

    // conjugate function
    pub fn conjugate(&self) -> Self {
        Quaternion {
            qw: self.qw,
            qx: -self.qx,
            qy: -self.qy,
            qz: -self.qz,
        }
    }

    pub fn norm(&self) -> f32 {
        (self.qw * self.qw + self.qx * self.qx + self.qy * self.qy + self.qz * self.qz).sqrt()
    }
}

// Reload Add
impl Add for Quaternion {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        Quaternion {
            qw: self.qw + other.qw,
            qx: self.qx + other.qx,
            qy: self.qy + other.qy,
            qz: self.qz + other.qz,
        }
    }
}

// Reload Multiply
impl Mul for Quaternion {
    type Output = Self;

    fn mul(self, other: Self) -> Self {
        Self {
            qw: self.qw*other.qw - self.qx*other.qx - self.qy*other.qy - self.qz*other.qz,
            qx: self.qx*other.qw + self.qw*other.qx - self.qz*other.qy + self.qy*other.qz,
            qy: self.qy*other.qw + self.qz*other.qx + self.qw*other.qy - self.qx*other.qz,
            qz: self.qz*other.qw - self.qy*other.qx + self.qx*other.qy + self.qw*other.qz,
        }
    }
}

//Reload Neg
impl Neg for Quaternion {
    type Output = Self;

    fn neg(self) -> Self {
        Quaternion {
            qw: -self.qw,
            qx: -self.qx,
            qy: -self.qy,
            qz: -self.qz,
        }
    }
}

//Reload *： f32*Vector3
impl Mul<Quaternion> for f32 {
    type Output = Quaternion;

    fn mul(self, q: Quaternion) -> Quaternion {
        Quaternion {
            qw: self * q.qw,
            qx: self * q.qx,
            qy: self * q.qy,
            qz: self * q.qz,
        }
    }
}

impl Quaternion {
    pub fn from_euler_angles(roll: f32, pitch: f32, yaw: f32) -> Self {
        let (cy, sy) = ((yaw * 0.5).cos(), (yaw * 0.5).sin());
        let (cp, sp) = ((pitch * 0.5).cos(), (pitch * 0.5).sin());
        let (cr, sr) = ((roll * 0.5).cos(), (roll * 0.5).sin());

        Self {
            qw: cr * cp * cy + sr * sp * sy,
            qx: sr * cp * cy - cr * sp * sy,
            qy: cr * sp * cy + sr * cp * sy,
            qz: cr * cp * sy - sr * sp * cy,
        }
    }
}


/*****************************************************************
 * Vector2 structure definition
 ****************************************************************/
 #[derive(Clone, Copy, Debug)]
 pub struct Vector2 {
    pub x: f32,
    pub y: f32,
}

impl Vector2 {
    pub fn new(x: f32, y: f32) -> Self {
        Vector2{x, y}
    }


    pub fn dot_product(self, vec: Vector3) -> f32 {
        self.x*vec.x + self.y*vec.y
    }

    pub fn norm(self) -> f32 {
        (self.x*self.x + self.y*self.y).sqrt()
    }
}

//Reload Add
impl Add for Vector2 {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        Vector2 {
            x: self.x + other.x,
            y: self.y + other.y,
        }
    }
}

//Reload Sub
impl Sub for Vector2 {
    type Output = Self;

    fn sub(self, other: Self) -> Self {
        Vector2 {
            x: self.x - other.x,
            y: self.y - other.y,
        }
    }
}

//Reload Neg
impl Neg for Vector2{
    type Output = Self;

    fn neg(self) -> Self {
        Vector2 {
            x: -self.x,
            y: -self.y,
        }
    }
}

//Reload *: Vector2*f32
impl Mul<f32> for Vector2 {
    type Output = Self;

    fn mul(self, scalar: f32) -> Self {
        Vector2 {
            x: self.x * scalar,
            y: self.y * scalar,
        }
    }
}

//Reload *： f32*Vector3
impl Mul<Vector2> for f32 {
    type Output = Vector2;

    fn mul(self, vec: Vector2) -> Vector2 {
        Vector2 {
            x: self * vec.x,
            y: self * vec.y,
        }
    }
}

/*****************************************************************
 * Vector3 structure definition
 ****************************************************************/
 #[derive(Clone, Copy, Debug)]
 pub struct Vector3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vector3 {
    pub fn new(x: f32, y: f32, z: f32) -> Self {
        Vector3{x, y, z}
    }

    // calculate cross product
    pub fn cross(self, other: Vector3) -> Vector3 {
        Vector3 {
            x: self.y * other.z - self.z * other.y,
            y: self.z * other.x - self.x * other.z,
            z: self.x * other.y - self.y * other.x,
        }
    }

    pub fn dot_product(self, vec: Vector3) -> f32 {
        self.x*vec.x + self.y*vec.y + self.z*vec.z
    }

    pub fn norm(self) -> f32 {
        (self.x*self.x + self.y*self.y + self.z*self.z).sqrt()
    }
}

//Reload Add
impl Add for Vector3 {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        Vector3 {
            x: self.x + other.x,
            y: self.y + other.y,
            z: self.z + other.z,
        }
    }
}

//Reload Sub
impl Sub for Vector3 {
    type Output = Self;

    fn sub(self, other: Self) -> Self {
        Vector3 {
            x: self.x - other.x,
            y: self.y - other.y,
            z: self.z - other.z,
        }
    }
}

//Reload Neg
impl Neg for Vector3 {
    type Output = Self;

    fn neg(self) -> Self {
        Vector3 {
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }
}

//Reload *: Vector3*f32
impl Mul<f32> for Vector3 {
    type Output = Self;

    fn mul(self, scalar: f32) -> Self {
        Vector3 {
            x: self.x * scalar,
            y: self.y * scalar,
            z: self.z * scalar,
        }
    }
}

//Reload *： f32*Vector3
impl Mul<Vector3> for f32 {
    type Output = Vector3;

    fn mul(self, vec: Vector3) -> Vector3 {
        Vector3 {
            x: self * vec.x,
            y: self * vec.y,
            z: self * vec.z,
        }
    }
}


/*****************************************************************
 * Vector4 structure definition
 ****************************************************************/
 #[derive(Clone, Copy, Debug)]
 pub struct Vector4 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub k: f32,
}

impl Vector4 {
    pub fn new(x: f32, y: f32, z: f32, k: f32) -> Self {
        Vector4{x, y, z, k}
    }
}

//Reload Add
impl Add for Vector4 {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        Vector4 {
            x: self.x + other.x,
            y: self.y + other.y,
            z: self.z + other.z,
            k: self.k + other.k,
        }
    }
}

//Reload Sub
impl Sub for Vector4 {
    type Output = Self;

    fn sub(self, other: Self) -> Self {
        Vector4 {
            x: self.x - other.x,
            y: self.y - other.y,
            z: self.z - other.z,
            k: self.k - other.k,
        }
    }
}

//Reload Neg
impl Neg for Vector4 {
    type Output = Self;

    fn neg(self) -> Self {
        Vector4 {
            x: -self.x,
            y: -self.y,
            z: -self.z,
            k: -self.k,
        }
    }
}

//Reload Mul with a f32
impl Mul<f32> for Vector4 {
    type Output = Self;

    fn mul(self, scalar: f32) -> Self {
        Vector4 {
            x: self.x * scalar,
            y: self.y * scalar,
            z: self.z * scalar,
            k: self.k * scalar,
        }
    }
}

//Reload *： f32*Vector3
impl Mul<Vector4> for f32 {
    type Output = Vector4;

    fn mul(self, vec: Vector4) -> Vector4 {
        Vector4 {
            x: self * vec.x,
            y: self * vec.y,
            z: self * vec.z,
            k: self * vec.k,
        }
    }
}


/*****************************************************************
 * Matrix(3x3) structure definition
 ****************************************************************/
 #[derive(Clone, Copy, Debug)]
 pub struct Matrix3 {
    data: [[f32; 3]; 3],
}

impl Matrix3 {
    pub fn new(data: [[f32; 3]; 3]) -> Self {
        Matrix3 { data }
    }

    pub fn transpose(self) -> Self {
        Matrix3::new([
            [self.data[0][0], self.data[1][0], self.data[2][0]],
            [self.data[0][1], self.data[1][1], self.data[2][1]],
            [self.data[0][2], self.data[1][2], self.data[2][2]],
        ])
    }
}

// Reload Multiplication with a 3-dim vector
impl Mul<Vector3> for Matrix3 {
    type Output = Vector3;

    fn mul(self, vec: Vector3) -> Vector3 {
        Vector3 {
            x: self.data[0][0] * vec.x + self.data[0][1] * vec.y + self.data[0][2] * vec.z,
            y: self.data[1][0] * vec.x + self.data[1][1] * vec.y + self.data[1][2] * vec.z,
            z: self.data[2][0] * vec.x + self.data[2][1] * vec.y + self.data[2][2] * vec.z,
        }
    }
}


// Reload Multiplication with a 3-dim vector
impl Sub<Matrix3> for Matrix3 {
    type Output = Matrix3;

    fn sub(self, mat: Matrix3) -> Matrix3 {
        Matrix3::new([
            [self.data[0][0]-mat.data[0][0], self.data[0][1]-mat.data[0][1], self.data[0][2]-mat.data[0][2]],
            [self.data[1][0]-mat.data[1][0], self.data[1][1]-mat.data[1][1], self.data[1][2]-mat.data[1][2]],
            [self.data[2][0]-mat.data[2][0], self.data[2][1]-mat.data[2][1], self.data[2][2]-mat.data[2][2]],
        ])
    }
}


// Reload Multiplication with a matrix
impl Mul<Matrix3> for Matrix3 {
    type Output = Matrix3;

    fn mul(self, rhs: Matrix3) -> Matrix3 {
        let mut result = [[0.0; 3]; 3];

        for i in 0..3 {
            for j in 0..3 {
                for k in 0..3 {
                    result[i][j] += self.data[i][k] * rhs.data[k][j];
                }
            }
        }

        Matrix3::new(result)
    }
}

/*****************************************************************
 * Matrix(4x4) structure definition
 ****************************************************************/
 #[derive(Clone, Copy, Debug)]
 pub struct Matrix4 {
    data: [[f32; 4]; 4],
}

impl Matrix4 {
    pub fn new(data: [[f32; 4]; 4]) -> Self {
        Matrix4 { data }
    }
}

// Reload Multiplication with a 4-dim vector
impl Mul<Vector4> for Matrix4 {
    type Output = Vector4;

    fn mul(self, vec: Vector4) -> Vector4 {
        Vector4 {
            x: self.data[0][0] * vec.x + self.data[0][1] * vec.y + self.data[0][2] * vec.z + self.data[0][3] * vec.k,
            y: self.data[1][0] * vec.x + self.data[1][1] * vec.y + self.data[1][2] * vec.z + self.data[1][3] * vec.k,
            z: self.data[2][0] * vec.x + self.data[2][1] * vec.y + self.data[2][2] * vec.z + self.data[2][3] * vec.k,
            k: self.data[3][0] * vec.x + self.data[3][1] * vec.y + self.data[3][2] * vec.z + self.data[3][3] * vec.k,
        }
    }
}



/*****************************************************************
 * Other utils
 ****************************************************************/
pub fn vector_augument(vec: Vector3) -> Quaternion {
    Quaternion::new(0.0, vec.x, vec.y, vec.z)
}


pub fn circle_dot(q: Quaternion, vec: Vector3) -> Vector3 {
    let q_temp = Quaternion::new(0.0, vec.x, vec.y, vec.z);
    let q_conj = q.conjugate();
    let q_result = q*q_temp*q_conj;

    Vector3::new(q_result.qx, q_result.qy, q_result.qz)
}


pub fn skew(omega: Vector3) -> Matrix3 {
    let rot_matrix = Matrix3::new([
        [0.0, -omega.z, omega.y],
        [omega.z, 0.0, -omega.x],
        [-omega.y, omega.x, 0.0],
    ]);

    rot_matrix
}


pub fn vee(rot: Matrix3) -> Vector3 {
    Vector3::new(-rot.data[1][2],rot.data[0][2],-rot.data[0][1])
}


pub fn clamp(val: f32, min: f32, max: f32) -> f32 {
    let mut val_r = val;
    if val > max {
        val_r = max;
    }
    else if val < min {
        val_r = min;
    }
    val_r
}


pub fn v3_clamp(vec3: Vector3, min: f32, max: f32) -> Vector3 {
    let clamp_x = clamp(vec3.x, min, max);
    let clamp_y = clamp(vec3.y, min, max);
    let clamp_z = clamp(vec3.z, min, max);

    Vector3::new(clamp_x, clamp_y, clamp_z)
}


pub fn quaternion_to_matrix(q: Quaternion) -> Matrix3 {
    let mut rot_matrix: Matrix3 = Matrix3::new([
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
    ]);

    rot_matrix.data[0][0] = q.qw*q.qw + q.qx*q.qx - q.qy*q.qy - q.qz*q.qz;
    rot_matrix.data[0][1] = 2.0 * (q.qx*q.qy - q.qw*q.qz);
    rot_matrix.data[0][2] = 2.0 * (q.qw*q.qy + q.qx*q.qz);

    rot_matrix.data[1][0] = 2.0 * (q.qx*q.qy + q.qw*q.qz);
    rot_matrix.data[1][1] = q.qw*q.qw - q.qx*q.qx + q.qy*q.qy - q.qz*q.qz;
    rot_matrix.data[1][2] = 2.0 * (q.qy*q.qz - q.qw*q.qx);

    rot_matrix.data[2][0] = 2.0 * (q.qx*q.qz - q.qw*q.qy);
    rot_matrix.data[2][1] = 2.0 * (q.qw*q.qx + q.qy*q.qz);
    rot_matrix.data[2][2] = q.qw*q.qw - q.qx*q.qx - q.qy*q.qy + q.qz*q.qz;

    rot_matrix
}


pub fn quaternion_to_matrix2(q: Quaternion) -> Matrix3 {
    let q_norm = (1.0/q.norm()) * q;

    let mut rot_matrix: Matrix3 = Matrix3::new([
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
    ]);

    rot_matrix.data[0][0] = 1.0 - 2.0*(q_norm.qy*q_norm.qy + q_norm.qz*q_norm.qz);
    rot_matrix.data[0][1] = 2.0 * (q_norm.qx*q_norm.qy - q_norm.qw*q_norm.qz);
    rot_matrix.data[0][2] = 2.0 * (q_norm.qw*q_norm.qy + q_norm.qx*q_norm.qz);

    rot_matrix.data[1][0] = 2.0 * (q_norm.qx*q_norm.qy + q_norm.qw*q_norm.qz);
    rot_matrix.data[1][1] = 1.0 - 2.0*(q_norm.qx*q_norm.qx + q_norm.qz*q_norm.qz);
    rot_matrix.data[1][2] = 2.0 * (q_norm.qy*q_norm.qz - q_norm.qw*q_norm.qx);

    rot_matrix.data[2][0] = 2.0 * (q_norm.qx*q_norm.qz - q_norm.qw*q_norm.qy);
    rot_matrix.data[2][1] = 2.0 * (q_norm.qw*q_norm.qx + q_norm.qy*q_norm.qz);
    rot_matrix.data[2][2] = 1.0 - 2.0*(q_norm.qx*q_norm.qx + q_norm.qy*q_norm.qy);

    rot_matrix
}


pub fn rotation_update(q: Quaternion, vec: Vector3, dt: f32) -> Quaternion {
    let omega_global = circle_dot(q, vec);
    // let omega_global = vec;

    let half_dt_omega = Quaternion::new(0.0, dt * omega_global.x, dt * omega_global.y, dt * omega_global.z);

    let mut q_next = q * half_dt_omega;

    q_next = (1.0/q_next.norm()) * q_next;

    q_next
}

#[derive(Debug, Copy, Clone)]
pub struct SO2 {
    value: f32, // rad, [-pi, pi]
}

impl SO2 {
    pub fn zero() -> SO2 {
        SO2 { value: 0.0 }
    }
    pub fn value(&self) -> f32 {
        self.value
    }

    pub fn new(value: f32) -> SO2 {
        let mut v = SO2 { value };
        v.normalize();
        v
    }

    // Normalize radians to be in range [-pi,pi]
    // See https://stackoverflow.com/questions/4633177/c-how-to-wrap-a-float-to-the-interval-pi-pi
    fn normalize(&mut self) {
        // Copy the sign of the value in radians to the value of pi.
        let signed_pi = PI.copysign(self.value);
        // Set the value of difference to the appropriate signed value between pi and -pi.
        self.value = (self.value + signed_pi) % (2.0 * PI) - signed_pi;
    }

    // returns the current value in radians [-pi, pi]
    pub fn rad(&self) -> f32 {
        self.value
    }

    pub fn cos(&self) -> f32 {
        self.value.cos()
    }

    pub fn sin(&self) -> f32 {
        self.value.sin()
    }

    // smallest signed difference
    // see https://stackoverflow.com/questions/1878907/how-can-i-find-the-smallest-difference-between-two-angles-around-a-point
    pub fn error(target: SO2, source: SO2) -> f32 {
        let d = target.value - source.value;
        d.sin().atan2(d.cos())
    }

    pub fn distance(a: SO2, b: SO2) -> f32 {
        assert!(a.value <= PI);
        assert!(a.value >= -PI);
        assert!(b.value <= PI);
        assert!(b.value >= -PI);

        let d = (a.value - b.value).abs();
        if d > PI {
            return 2.0 * PI - d;
        }
        d
    }
    pub fn add(&mut self, a: f32) -> SO2 {
        let mut v = SO2::new(self.value + a);
        v.normalize();
        v
    }
}

// wrap angle to [-pi, pi]
pub fn wrap_to_pi(mut a: f32) -> f32 {
    a = (a + PI) % (2.0 * PI);
    if a < 0.0 { a += 2.0 * PI; }
    a - PI
}
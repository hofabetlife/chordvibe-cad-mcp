//! Implicit Dynamic Time Integrator (`HHT-α`), Consistent/Lumped Mass Matrices,
//! Adaptive Time-Step Bisection, and Multi-Body Coupled Contact + Fracture Dynamics (`P5-T6`).
//!
//! Implements the unconditionally stable Hilber–Hughes–Taylor $\alpha$-method (`f64`):
//! - Parameters: $\alpha \in [-0.3, 0.0]$, $\beta = \frac{(1-\alpha)^2}{4}$, $\gamma = \frac{1-2\alpha}{2}$.
//! - Dynamic equilibrium on free DOFs:
//!   $$\mathbf{M}\mathbf{a}_{n+1} + (1+\alpha)\mathbf{C}\mathbf{v}_{n+1} - \alpha\mathbf{C}\mathbf{v}_n + (1+\alpha)\mathbf{f}_{\text{int}}(\mathbf{u}_{n+1}) - \alpha\mathbf{f}_{\text{int}}(\mathbf{u}_n) = (1+\alpha)\mathbf{f}_{\text{ext}}(t_{n+1}) - \alpha\mathbf{f}_{\text{ext}}(t_n)$$
//! - Effective Newton tangent:
//!   $$\mathbf{K}_{\text{eff}} = \frac{1}{\beta \Delta t^2}\mathbf{M} + \frac{(1+\alpha)\gamma}{\beta \Delta t}\mathbf{C} + (1+\alpha)\mathbf{K}_T(\mathbf{u}_{n+1})$$
//! - Exact consistent and strictly positive lumped mass matrices (`TET4` analytical; `TET10` exact
//!   quadratic consistent + HRZ positive lumping).
//! - Parallel `rayon` element evaluation, RCM sparse direct $LDL^T$ / `IC(0)-PCG` linear solves,
//!   adaptive step bisection on Newton non-convergence / plasticity / contact / fracture events,
//!   real-time progress callbacks, and lock-free `AtomicBool` cancellation.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

use nalgebra::{Matrix3, Vector3, Vector6};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::boundary::{BoundaryConditions, HubNodeSelector, ResolvedBoundary};
use crate::contact::{
    build_crack_self_contact_stencils_for_body, evaluate_crack_self_contact_for_body,
    measure_crack_self_penetration_for_body, update_crack_self_contact_multipliers,
    AnalyticalRigidSurface, ContactPairSpec, ContactSolverOptions, CrackFacePair,
    CrackSelfContactStencil, DeformedSurfaceMesh, EvaluatedCrackSelfContact,
    SelfContactSearchParams,
};
use crate::damage::{
    effective_stiffness_factor, evaluate_element_damage, DamageMaterialParams, ElementDamageState,
};
use crate::elasticity::{von_mises_from_voigt, GaussPointState, J2MaterialParams};
use crate::element::{
    rotate_voigt_stress, tet10_hrz_lumped_fraction, Tet10Element, Tet4Element, Vector12, Vector30,
};
use crate::error::FeaError;
use crate::fracture::{
    apply_face_splitting_step_with_map, compute_face_splitting_stiffness_scales,
    partition_fractured_body, ConservationCheck, DetachedFragment, FractureTopologyMode,
};
use crate::solver::{CsrMatrix, SolverOptions};
use crate::sparse_solver::{
    solve_linear_robust, solve_pcg_with_ldlt_precond, solve_spd_newton_cached, LinearSolverKind,
    SparseSolverCache,
};
use crate::tetra_mesh::TetrahedralMesh;

/// Minimum element count before switching element evaluation loops to `rayon` multi-threading.
const DYNAMICS_PAR_THRESHOLD: usize = 64;

// ============================================================================
// Public Configuration & Telemetry Data Structures
// ============================================================================

/// Finite-element mass matrix formulation for dynamic integration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum MassMatrixKind {
    /// Full consistent mass matrix $\mathbf{M}^e = \int_{\Omega_e} \rho \mathbf{N}^T \mathbf{N} \, dV$.
    #[default]
    Consistent,
    /// Strictly positive diagonal lumped mass matrix (exact $1/4$ for `TET4`; HRZ lumping
    /// $1/36$ corner, $4/27$ mid-edge for `TET10`).
    Lumped,
}

/// Time modulation curve scaling the static `BoundaryConditions` nodal forces over time.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum TimeForceCurve {
    /// Constant scale factor over the full simulation (default `1.0`).
    Constant(f64),
    /// Linear ramp from `0.0` at $t = 0$ to `1.0` at $t \ge \text{duration\_s}$.
    Ramp { duration_s: f64 },
    /// Rectangular pulse of amplitude `amplitude` active for `start_s <= t <= end_s`.
    Pulse {
        start_s: f64,
        end_s: f64,
        amplitude: f64,
    },
    /// Smooth sinusoidal excitation `amplitude * sin(2 * pi * frequency_hz * t + phase_rad)`.
    Sine {
        frequency_hz: f64,
        amplitude: f64,
        phase_rad: f64,
    },
}

impl Default for TimeForceCurve {
    fn default() -> Self {
        Self::Constant(1.0)
    }
}

impl TimeForceCurve {
    /// Evaluates the scalar force multiplier at time `t_s` (seconds).
    #[inline]
    pub fn evaluate(&self, t_s: f64) -> f64 {
        match *self {
            Self::Constant(c) => c,
            Self::Ramp { duration_s } => {
                if duration_s <= 1e-15 {
                    1.0
                } else {
                    (t_s / duration_s).clamp(0.0, 1.0)
                }
            }
            Self::Pulse {
                start_s,
                end_s,
                amplitude,
            } => {
                if t_s >= start_s && t_s <= end_s {
                    amplitude
                } else {
                    0.0
                }
            }
            Self::Sine {
                frequency_hz,
                amplitude,
                phase_rad,
            } => amplitude * (2.0 * std::f64::consts::PI * frequency_hz * t_s + phase_rad).sin(),
        }
    }
}

/// Strategy for handling initial geometric overlap ($g_0 < 0$) between contact surfaces at $t = 0$ (`P5-T23`).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub enum InitialContactOverlapMode {
    /// Suppress non-physical $t = 0$ penalty impulse by recording a per-node initial gap offset
    /// $\Delta g_0 = (\delta_{\text{smooth}} - g_0)^+$ that decays monotonically after accepted steps
    /// as the node separates (default; prevents explosive shock on coarse / zero-backlash meshes).
    #[default]
    Offset,
    /// Start stress-free at $t = 0$ ($\Delta g(0) = \Delta g_0$) and smoothly resolve the initial
    /// interference over `duration_s` seconds via a $C^2$ cosine ramp (for shrink / press fits).
    RampIn {
        /// Ramp-in duration in seconds (clamped to $\ge \Delta t_0$ when $\le 0$).
        duration_s: f64,
    },
    /// Legacy strict penalty evaluation at $t = 0$ without initial gap adjustment (still logs a
    /// diagnostic `"initial_contact_overlap"` timeline event when initial overlap is detected).
    Strict,
}

/// Configuration options for the implicit `HHT-α` dynamic FEA integrator (`P5-T6`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HhtOptions {
    /// Hilber–Hughes–Taylor algorithmic damping parameter $\alpha \in [-0.3, 0.0]$.
    /// `0.0` recovers exact energy-conserving trapezoidal Newmark ($\beta = 1/4, \gamma = 1/2$);
    /// `-0.05`..`-0.1` adds mild high-frequency numerical dissipation for contact/fracture shocks.
    pub alpha: f64,
    /// Total simulated physical duration $T$ in seconds.
    pub total_time_s: f64,
    /// Initial time step $\Delta t_0$ in seconds.
    pub dt_initial_s: f64,
    /// Minimum adaptive time step $\Delta t_{\min}$ in seconds before failing a step.
    pub dt_min_s: f64,
    /// Maximum adaptive time step $\Delta t_{\max}$ in seconds.
    pub dt_max_s: f64,
    /// Consistent vs lumped mass matrix formulation.
    pub mass_matrix_kind: MassMatrixKind,
    /// Mass-proportional Rayleigh damping coefficient $c_M$ ($\mathbf{C} = c_M \mathbf{M} + c_K \mathbf{K}_0$).
    pub rayleigh_mass_alpha: f64,
    /// Stiffness-proportional Rayleigh damping coefficient $c_K$.
    pub rayleigh_stiffness_beta: f64,
    /// Linear solver backend (`Auto`, `SparseDirectLdlt`, `IcPcg`, `SsorPcg`, `JacobiPcg`).
    pub linear_solver: LinearSolverKind,
    /// Linear solver tolerance and iteration cap.
    pub linear_solver_options: SolverOptions,
    /// Enable Co-Rotated FEM finite-rotation kinematics ($\mathbf{F} = \mathbf{R}\mathbf{U}$).
    pub corotated: bool,
    /// Include symmetrized geometric stiffness in the Newton tangent.
    pub include_geometric_stiffness: bool,
    /// Enable $J_2$ elastoplasticity (`false` enforces purely elastic material response).
    pub enable_plasticity: bool,
    /// Enable continuum damage, element erosion, and detached-fragment extraction.
    pub enable_fracture: bool,
    /// Maximum Newton–Raphson equilibrium iterations per time step (default `15`).
    pub max_newton_iterations: usize,
    /// Relative out-of-balance force residual convergence tolerance (default `1e-6`).
    pub force_tolerance: f64,
    /// Enable backtracking line search on nonlinear steps (default `true`).
    pub enable_line_search: bool,
    /// Maximum consecutive adaptive bisections allowed for a single time step (default `10`).
    pub max_bisections_per_step: usize,
    /// Maximum single-step scalar damage increment before triggering adaptive bisection (default `0.45`).
    pub max_damage_jump_per_step: f64,
    /// Maximum single-step equivalent plastic strain increment before triggering adaptive bisection (default `0.08`).
    pub max_plastic_jump_per_step: f64,
    /// Dimensionless contact penalty multiplier $\kappa$ where $\epsilon_n = \kappa E / h$ (default `8.0`).
    pub contact_penalty_scale: f64,
    /// Policy for handling initial geometric overlap ($g_0 < 0$) between contact pairs at $t = 0$ (`P5-T23`).
    #[serde(default)]
    pub initial_overlap_mode: InitialContactOverlapMode,
    /// Minimum physical interval between recorded frame snapshots in seconds (`0.0` records every step up to `max_frames`).
    pub output_interval_s: f64,
    /// Hard upper bound on stored frames in the report (default `600`).
    pub max_frames: usize,
    /// Minimum element count for a detached connected component to spawn as a [`DetachedFragment`].
    pub min_fragment_elements: usize,
    /// Fracture topology mode when `enable_fracture` is enabled (`ElementErosion` or `FaceSplitting`, `P5-T57`).
    #[serde(default)]
    pub fracture_topology_mode: FractureTopologyMode,
    /// Minimum alignment $|\mathbf{n}_{\text{face}} \cdot \mathbf{n}_1|$ for splitting an interior
    /// face in `FaceSplitting` mode (default `0.35`).
    #[serde(default = "default_face_split_normal_alignment")]
    pub face_split_normal_alignment: f64,
    /// Maximum allowable unilateral crack-bank self-penetration tolerance in meters (`P5-T57`, default `1e-5`).
    #[serde(default = "default_crack_max_penetration_tol")]
    pub crack_max_penetration_tol: f64,
    /// Coulomb friction coefficient $\mu \ge 0$ between opposing split crack banks (default `0.0`).
    #[serde(default)]
    pub crack_self_contact_friction: f64,
}

fn default_face_split_normal_alignment() -> f64 {
    0.35
}

fn default_crack_max_penetration_tol() -> f64 {
    1e-5
}

impl Default for HhtOptions {
    fn default() -> Self {
        Self {
            alpha: -0.05,
            total_time_s: 0.02,
            dt_initial_s: 1e-3,
            dt_min_s: 1e-6,
            dt_max_s: 5e-3,
            mass_matrix_kind: MassMatrixKind::Consistent,
            rayleigh_mass_alpha: 0.0,
            rayleigh_stiffness_beta: 0.0,
            linear_solver: LinearSolverKind::Auto,
            linear_solver_options: SolverOptions {
                tolerance: 1e-10,
                max_iterations: 6000,
            },
            corotated: true,
            include_geometric_stiffness: false,
            enable_plasticity: true,
            enable_fracture: true,
            max_newton_iterations: 25,
            force_tolerance: 1e-6,
            enable_line_search: true,
            max_bisections_per_step: 10,
            max_damage_jump_per_step: 0.45,
            max_plastic_jump_per_step: 0.08,
            contact_penalty_scale: 2.0,
            initial_overlap_mode: InitialContactOverlapMode::Offset,
            output_interval_s: 0.0,
            max_frames: 600,
            min_fragment_elements: 1,
            fracture_topology_mode: FractureTopologyMode::ElementErosion,
            face_split_normal_alignment: default_face_split_normal_alignment(),
            crack_max_penetration_tol: default_crack_max_penetration_tol(),
            crack_self_contact_friction: 0.0,
        }
    }
}

impl HhtOptions {
    /// Clamped HHT-$\alpha$ parameter guaranteed to lie in $[-0.3, 0.0]$ for unconditional stability.
    #[inline]
    pub fn clamped_alpha(&self) -> f64 {
        self.alpha.clamp(-0.3, 0.0)
    }

    /// Associated Newmark $\beta = \frac{(1 - \alpha)^2}{4}$ parameter.
    #[inline]
    pub fn beta(&self) -> f64 {
        let a = self.clamped_alpha();
        0.25 * (1.0 - a) * (1.0 - a)
    }

    /// Associated Newmark $\gamma = \frac{1 - 2\alpha}{2}$ parameter.
    #[inline]
    pub fn gamma(&self) -> f64 {
        let a = self.clamped_alpha();
        0.5 * (1.0 - 2.0 * a)
    }
}

fn default_lock_transverse_dyn() -> bool {
    true
}

/// Time-dependent actuation / constraint drive for a dynamic `Revolute` hub coupling (`P5-T14`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum DynamicRevoluteDrive {
    /// Prescribed finite shaft rotation law $\theta(t)$ driven at target angular velocity
    /// with optional $C^2$ cosine startup ramp over `ramp_duration_s` and optional travel limits.
    PrescribedVelocity {
        /// Target angular velocity $\omega$ in rad/s about the hub axis.
        angular_velocity_rad_s: f64,
        /// Initial angle $\theta_0$ at $t = 0$ in radians.
        #[serde(default)]
        initial_angle_rad: f64,
        /// Smooth $C^2$ startup ramp duration in seconds (`0.0` = constant velocity from $t = 0$).
        #[serde(default)]
        ramp_duration_s: f64,
        /// Optional travel limits `[min_rad, max_rad]`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        limits: Option<[f64; 2]>,
    },
    /// 1-DOF dynamic rotational pilot driven by a smooth torque-limited velocity motor:
    /// $\tau_{\text{motor}}(\dot{\theta}) = \frac{c_m (\omega_{\text{ref}}(t) - \dot{\theta})}{\sqrt{1 + (c_m (\omega_{\text{ref}}(t) - \dot{\theta}) / \tau_{\max})^2}}$.
    Motor {
        /// Desired angular velocity $\omega_{\text{target}}$ in rad/s.
        target_velocity_rad_s: f64,
        /// Maximum motor torque magnitude $\tau_{\max} \ge 0$ in N·m.
        max_torque_nm: f64,
        /// Proportional velocity gain $c_m$ in N·m·s/rad (`<= 0.0` auto-tunes from rotor inertia and `max_torque_nm`).
        #[serde(default)]
        velocity_gain_nm_s_per_rad: f64,
        /// Optional smooth startup ramp duration in seconds for `target_velocity_rad_s`.
        #[serde(default)]
        ramp_duration_s: f64,
        /// Optional travel limits `[min_rad, max_rad]`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        limits: Option<[f64; 2]>,
    },
    /// 1-DOF dynamic rotational pilot free to spin under contact/inertial forces plus optional
    /// applied torque, viscous damping, torsional load spring, and travel limits:
    /// $\tau_{\text{net}}(\theta, \dot{\theta}) = \tau_{\text{app}} - c_\theta \dot{\theta} - k_\theta (\theta - \theta_{\text{ref}})$.
    FreeTorque {
        /// Constant external axial torque $\tau_{\text{app}}$ in N·m.
        #[serde(default)]
        applied_torque_nm: f64,
        /// Viscous bearing/load damping $c_\theta \ge 0$ in N·m·s/rad.
        #[serde(default)]
        viscous_damping_nm_s_per_rad: f64,
        /// Torsional load spring stiffness $k_\theta \ge 0$ in N·m/rad.
        #[serde(default)]
        torsional_stiffness_nm_per_rad: f64,
        /// Torsional spring reference angle $\theta_{\text{ref}}$ in radians.
        #[serde(default)]
        reference_angle_rad: f64,
        /// Optional travel limits `[min_rad, max_rad]`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        limits: Option<[f64; 2]>,
    },
}

/// Time-dependent actuation / constraint drive for a dynamic `Prismatic` hub coupling (`P5-T14`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum DynamicPrismaticDrive {
    /// Prescribed linear translation law $s(t)$ along the prismatic axis.
    PrescribedVelocity {
        /// Target linear velocity $v$ in m/s along the hub axis.
        velocity_m_s: f64,
        /// Initial displacement $s_0$ at $t = 0$ in meters.
        #[serde(default)]
        initial_displacement_m: f64,
        /// Smooth $C^2$ startup ramp duration in seconds (`0.0` = constant velocity from $t = 0$).
        #[serde(default)]
        ramp_duration_s: f64,
        /// Optional travel limits `[min_m, max_m]`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        limits: Option<[f64; 2]>,
    },
    /// 1-DOF dynamic translational pilot driven by a smooth force-limited velocity motor.
    Motor {
        /// Desired linear velocity $v_{\text{target}}$ in m/s.
        target_velocity_m_s: f64,
        /// Maximum motor force magnitude $F_{\max} \ge 0$ in Newtons.
        max_force_n: f64,
        /// Proportional velocity gain $c_m$ in N·s/m (`<= 0.0` auto-tunes from body mass and `max_force_n`).
        #[serde(default)]
        velocity_gain_n_s_per_m: f64,
        /// Optional smooth startup ramp duration in seconds for `target_velocity_m_s`.
        #[serde(default)]
        ramp_duration_s: f64,
        /// Optional travel limits `[min_m, max_m]`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        limits: Option<[f64; 2]>,
    },
    /// 1-DOF dynamic translational pilot free to slide under contact/inertial forces plus
    /// optional applied force, viscous damping, axial spring, and travel limits.
    FreeForce {
        /// Constant external axial force $F_{\text{app}}$ in Newtons.
        #[serde(default)]
        applied_force_n: f64,
        /// Viscous damping $c_s \ge 0$ in N·s/m.
        #[serde(default)]
        viscous_damping_n_s_per_m: f64,
        /// Axial spring stiffness $k_s \ge 0$ in N/m.
        #[serde(default)]
        axial_stiffness_n_per_m: f64,
        /// Axial spring reference displacement $s_{\text{ref}}$ in meters.
        #[serde(default)]
        reference_disp_m: f64,
        /// Optional travel limits `[min_m, max_m]`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        limits: Option<[f64; 2]>,
    },
}

/// Dynamic kinematic RBE2 hub coupling attached to a deformable body inside `HHT-α` (`P5-T14`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum DynamicHubCoupling {
    /// 1-DOF rotational shaft/bore hub coupling with exact finite-rotation $SO(3)$ kinematics.
    Revolute {
        /// Optional human-readable identifier (e.g., matching `JointHubCouplingSpec::joint_id`).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        name: Option<String>,
        /// Point on the rotation axis in meters.
        pivot: [f64; 3],
        /// Rotation axis direction (automatically normalized).
        axis: [f64; 3],
        /// Node selector identifying the hub/bore boundary nodes.
        selector: HubNodeSelector,
        /// Prescribed motion law, torque-limited velocity motor, or free/loaded rotational pilot.
        drive: DynamicRevoluteDrive,
    },
    /// 1-DOF translational slider/platen hub coupling along `axis`.
    Prismatic {
        /// Optional human-readable identifier.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        name: Option<String>,
        /// Translation axis direction (automatically normalized).
        axis: [f64; 3],
        /// Node selector identifying the coupled boundary nodes.
        selector: HubNodeSelector,
        /// Prescribed motion law, force-limited velocity motor, or free/loaded translational pilot.
        drive: DynamicPrismaticDrive,
        /// If `true`, transverse DOFs perpendicular to `axis` are locked to 0 (rigid slider).
        #[serde(default = "default_lock_transverse_dyn")]
        lock_transverse: bool,
    },
    /// 0-DOF rigidly fixed hub/bore mount.
    Fixed {
        /// Optional human-readable identifier.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        name: Option<String>,
        /// Node selector identifying the fixed boundary nodes.
        selector: HubNodeSelector,
    },
}

/// Instantaneous kinematic state and reaction wrench on a dynamic hub coupling (`P5-T14`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DynamicHubReaction {
    /// Body index in the coupled dynamic simulation.
    pub body_index: usize,
    /// Part identifier.
    pub part_id: String,
    /// Hub coupling name or joint ID.
    pub hub_name: String,
    /// Joint kind (`"revolute"`, `"prismatic"`, or `"fixed"`).
    pub kind: String,
    /// Number of active mesh nodes coupled to this hub.
    pub node_count: usize,
    /// Current scalar joint coordinate (`rad` for revolute, `m` for prismatic, `0.0` for fixed).
    pub coordinate: f64,
    /// Current scalar joint velocity (`rad/s` for revolute, `m/s` for prismatic, `0.0` for fixed).
    pub velocity: f64,
    /// Axial reaction torque (`N·m`) for revolute, axial reaction force (`N`) for prismatic, or net force norm (`N`) for fixed.
    pub reaction_effort: f64,
    /// Net 3D reaction force vector `[Fx, Fy, Fz]` exerted by the hub on the body (N).
    pub reaction_force_n: [f64; 3],
    /// Net 3D reaction torque vector `[Tx, Ty, Tz]` about the pivot exerted by the hub on the body (N·m).
    pub reaction_torque_nm: [f64; 3],
}

/// Deformable body specification for implicit dynamic `HHT-α` simulation.
#[derive(Debug, Clone)]
pub struct DynamicBodySpec {
    /// Unique identifier of the part/body.
    pub part_id: String,
    /// Volumetric tetrahedral mesh (`TET4` or `TET10`).
    pub mesh: TetrahedralMesh,
    /// $J_2$ elastoplastic constitutive parameters.
    pub material: J2MaterialParams,
    /// Material mass density $\rho$ in kg/m³.
    pub density_kg_m3: f64,
    /// Dirichlet supports and baseline Neumann nodal loads.
    pub boundary: BoundaryConditions,
    /// Dynamic RBE2 hub couplings (`Revolute`, `Prismatic`, `Fixed`) (`P5-T14`).
    pub hub_couplings: Vec<DynamicHubCoupling>,
    /// Optional initial nodal displacement vector (`node_count * 3`, meters).
    pub initial_displacement: Option<Vec<f64>>,
    /// Optional initial nodal velocity vector (`node_count * 3`, m/s).
    pub initial_velocity: Option<Vec<f64>>,
    /// Uniform gravitational acceleration vector in m/s² (default `[0.0; 3]`).
    pub gravity: [f64; 3],
    /// Optional continuum damage / fracture parameters.
    pub damage_params: Option<DamageMaterialParams>,
    /// Time modulation applied to `boundary` Neumann forces.
    pub force_curve: TimeForceCurve,
}

impl DynamicBodySpec {
    /// Creates a new dynamic body specification with zero initial displacement/velocity and zero gravity.
    pub fn new(
        part_id: impl Into<String>,
        mesh: TetrahedralMesh,
        material: J2MaterialParams,
        density_kg_m3: f64,
    ) -> Self {
        Self {
            part_id: part_id.into(),
            mesh,
            material,
            density_kg_m3,
            boundary: BoundaryConditions::new(),
            hub_couplings: Vec::new(),
            initial_displacement: None,
            initial_velocity: None,
            gravity: [0.0; 3],
            damage_params: None,
            force_curve: TimeForceCurve::Constant(1.0),
        }
    }

    /// Attaches boundary conditions.
    pub fn with_boundary(mut self, boundary: BoundaryConditions) -> Self {
        self.boundary = boundary;
        self
    }

    /// Sets initial nodal displacement vector (`node_count * 3`, meters).
    pub fn with_initial_displacement(mut self, u0: Vec<f64>) -> Self {
        self.initial_displacement = Some(u0);
        self
    }

    /// Sets initial nodal velocity vector (`node_count * 3`, m/s).
    pub fn with_initial_velocity(mut self, v0: Vec<f64>) -> Self {
        self.initial_velocity = Some(v0);
        self
    }

    /// Sets uniform initial velocity `[vx, vy, vz]` (m/s) on all free nodes.
    pub fn with_uniform_initial_velocity(mut self, velocity: [f64; 3]) -> Self {
        let n = self.mesh.node_count();
        let mut v0 = vec![0.0; n * 3];
        for i in 0..n {
            v0[3 * i] = velocity[0];
            v0[3 * i + 1] = velocity[1];
            v0[3 * i + 2] = velocity[2];
        }
        self.initial_velocity = Some(v0);
        self
    }

    /// Sets uniform gravity vector in m/s².
    pub fn with_gravity(mut self, gravity: [f64; 3]) -> Self {
        self.gravity = gravity;
        self
    }

    /// Attaches local continuum damage/fracture parameters.
    pub fn with_damage(mut self, damage: DamageMaterialParams) -> Self {
        self.damage_params = Some(damage);
        self
    }

    /// Sets time-modulation curve for external Neumann loads.
    pub fn with_force_curve(mut self, curve: TimeForceCurve) -> Self {
        self.force_curve = curve;
        self
    }

    /// Attaches a single dynamic hub coupling (`P5-T14`).
    pub fn with_hub_coupling(mut self, hub: DynamicHubCoupling) -> Self {
        self.hub_couplings.push(hub);
        self
    }

    /// Appends multiple dynamic hub couplings (`P5-T14`).
    pub fn with_hub_couplings(mut self, hubs: Vec<DynamicHubCoupling>) -> Self {
        self.hub_couplings.extend(hubs);
        self
    }
}

/// Active contact force record captured at a simulation frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DynamicContactForce {
    /// Contact pair index in `pairs`.
    pub pair_index: usize,
    /// Slave body index.
    pub slave_body: usize,
    /// Master body index (`None` for analytical rigid surface).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub master_body: Option<usize>,
    /// World contact point in meters.
    pub point_m: [f64; 3],
    /// Outward master unit normal at contact point.
    pub normal: [f64; 3],
    /// Compressive normal contact force magnitude in Newtons ($\ge 0$).
    pub normal_force_n: f64,
    /// Tangential frictional contact force vector in Newtons.
    pub tangential_force_n: [f64; 3],
    /// Geometric penetration depth in meters ($\ge 0$).
    pub penetration_m: f64,
}

/// Instantaneous system energy balance snapshot (Joules).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct DynamicEnergyBalance {
    /// Kinetic energy $E_k = \frac{1}{2}\mathbf{v}^T \mathbf{M} \mathbf{v}$ (J).
    pub kinetic_j: f64,
    /// Recoverable elastic strain energy $E_e = \int w_e \, dV$ (J).
    pub elastic_j: f64,
    /// Cumulative irreversible plastic dissipation $E_p = \int w_p \, dV$ (J).
    pub plastic_j: f64,
    /// Cumulative fracture surface energy dissipation $E_f$ (J).
    pub fracture_j: f64,
    /// Cumulative external work $W_{\text{ext}}$ (J).
    pub external_work_j: f64,
    /// Total mechanical energy $E_{\text{mech}} = E_k + E_e$ (J).
    pub total_mechanical_j: f64,
    /// Total internal + kinetic energy $E_{\text{tot}} = E_k + E_e + E_p + E_f$ (J).
    pub total_energy_j: f64,
}

/// Per-body per-frame deformed state and physical fields stored in the simulation cache.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DynamicBodyFrame {
    /// Identifier of the body/part.
    pub part_id: String,
    /// Total mesh nodes.
    pub node_count: usize,
    /// Deformed nodal world coordinates $\mathbf{x}(t) = \mathbf{X} + \mathbf{u}(t)$ in meters.
    pub deformed_positions: Vec<[f64; 3]>,
    /// Nodal displacement vectors $\mathbf{u}(t)$ in meters.
    pub displacements: Vec<[f64; 3]>,
    /// Nodal velocity vectors $\mathbf{v}(t)$ in m/s.
    pub velocities: Vec<[f64; 3]>,
    /// Nodal-averaged Cauchy von Mises stress $\sigma_{vM}$ in Pascals.
    pub nodal_von_mises_pa: Vec<f64>,
    /// Nodal-averaged equivalent plastic strain $\bar{\varepsilon}_p$ (dimensionless).
    pub nodal_equiv_plastic_strain: Vec<f64>,
    /// Nodal-averaged continuum scalar damage $D \in [0, 1]$.
    pub nodal_damage: Vec<f64>,
    /// Indices of currently eroded elements.
    pub eroded_element_indices: Vec<usize>,
    /// Number of currently active (non-eroded, non-detached) elements.
    pub active_element_count: usize,
    /// Peak nodal displacement magnitude $\|\mathbf{u}\|_{\max}$ in meters.
    pub max_displacement_m: f64,
    /// Peak element von Mises stress in Pascals.
    pub max_von_mises_pa: f64,
    /// Peak element equivalent plastic strain.
    pub max_equiv_plastic_strain: f64,
    /// Peak element scalar damage $D \in [0, 1]$.
    pub max_damage: f64,
    /// Total interior faces split in `FaceSplitting` mode up to this frame (`P5-T57`).
    #[serde(default)]
    pub split_face_count: usize,
    /// Peak unilateral interpenetration depth between split crack banks at this frame in meters (`P5-T57`).
    #[serde(default)]
    pub max_crack_self_penetration_m: f64,
    /// Total repulsive normal contact force across active split crack banks at this frame in Newtons (`P5-T57`).
    #[serde(default)]
    pub crack_self_contact_force_n: f64,
}

/// Discrete event logged during a dynamic HHT-α bake.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DynamicTimelineEvent {
    /// Physical simulation time in seconds.
    pub time_s: f64,
    /// Event category (`"initial_contact_overlap"`, `"step_bisection"`, `"contact_impact"`,
    /// `"plastic_yield"`, `"crack_initiation"`, `"element_erosion"`, `"fragment_detachment"`,
    /// `"cancelled"`).
    pub kind: String,
    /// Optional affected part ID.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part_id: Option<String>,
    /// Human-readable description.
    pub description: String,
}

/// Complete cached simulation frame at time $t$.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DynamicFrameSnapshot {
    /// Zero-based sequential frame index.
    pub frame_index: usize,
    /// Physical simulation time $t$ in seconds.
    pub time_s: f64,
    /// Adaptive time step $\Delta t$ used to reach this frame (seconds; `0.0` for initial frame 0).
    pub dt_used_s: f64,
    /// Number of Newton–Raphson iterations consumed on the step reaching this frame.
    pub newton_iterations: usize,
    /// Per-body deformed coordinates and physical fields.
    pub bodies: Vec<DynamicBodyFrame>,
    /// Active contact forces at this frame.
    pub contact_forces: Vec<DynamicContactForce>,
    /// Detached rigid fragments spawned up to this frame.
    pub detached_fragments: Vec<DetachedFragment>,
    /// Energy balance at this frame.
    pub energy: DynamicEnergyBalance,
    /// Per-hub kinematic coordinates, velocities, and reaction wrenches at this frame (`P5-T14`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hub_reactions: Vec<DynamicHubReaction>,
}

/// Real-time progress telemetry emitted during an implicit dynamic bake (for SSE streaming).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DynamicProgressUpdate {
    /// Current simulated physical time in seconds.
    pub time_s: f64,
    /// Target total physical duration in seconds.
    pub total_time_s: f64,
    /// Completion percentage in `[0.0, 100.0]`.
    pub progress_pct: f64,
    /// Completed implicit time steps so far.
    pub step_count: usize,
    /// Cached frames stored so far.
    pub frame_count: usize,
    /// Current adaptive time step $\Delta t$ in seconds.
    pub current_dt_s: f64,
    /// Total adaptive bisections so far.
    pub bisections: usize,
    /// Total eroded elements across all bodies so far.
    pub eroded_elements: usize,
    /// Total detached rigid fragments spawned so far.
    pub detached_fragments: usize,
    /// Instantaneous peak von Mises stress across all bodies (Pa).
    pub max_von_mises_pa: f64,
}

/// Complete result of an implicit `HHT-α` coupled dynamic simulation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DynamicHhtReport {
    /// Cached timeline frames from $t = 0$ to $t_{\text{end}}$.
    pub frames: Vec<DynamicFrameSnapshot>,
    /// Discrete physical and solver events along the timeline.
    pub events: Vec<DynamicTimelineEvent>,
    /// All detached rigid fragments created across the simulation.
    pub all_detached_fragments: Vec<DetachedFragment>,
    /// Total converged implicit time steps executed.
    pub total_steps: usize,
    /// Total cumulative Newton–Raphson iterations.
    pub total_newton_iterations: usize,
    /// Total adaptive time-step bisections triggered.
    pub total_bisections: usize,
    /// Minimum adaptive time step used (seconds).
    pub min_dt_used_s: f64,
    /// Maximum adaptive time step used (seconds).
    pub max_dt_used_s: f64,
    /// Estimated explicit CFL critical time step $\Delta t_{\text{CFL}} = h_{\min} / c_d$ (seconds).
    pub cfl_critical_dt_s: f64,
    /// Maximum achieved CFL ratio $\Delta t_{\max,\text{used}} / \Delta t_{\text{CFL}}$.
    pub cfl_ratio_max: f64,
    /// Initial total mechanical energy $E_k(0) + E_e(0)$ in Joules.
    pub initial_total_energy_j: f64,
    /// Final total mechanical energy $E_k(T) + E_e(T)$ in Joules.
    pub final_total_energy_j: f64,
    /// Maximum percentage drift of mechanical energy $|E_{\text{mech}}(t) - E_{\text{mech}}(0)| / \max(E_{\text{mech}}(0), 10^{-18}) \times 100$.
    pub max_energy_drift_pct: f64,
    /// `true` if the simulation stopped early due to a cancellation request.
    pub cancelled: bool,
    /// Wall-clock execution time in milliseconds.
    pub elapsed_ms: f64,
    /// Total eroded elements across all bodies (always `0` in `FaceSplitting` mode, `P5-T57`).
    #[serde(default)]
    pub total_eroded_elements: usize,
    /// Total interior faces split across all bodies in `FaceSplitting` mode (`P5-T57`).
    #[serde(default)]
    pub total_split_faces: usize,
    /// Peak unilateral crack-bank self-penetration depth across all steps and bodies in meters (`P5-T57`).
    #[serde(default)]
    pub max_crack_self_penetration_m: f64,
    /// Exact mass & momentum conservation audits recorded whenever fragments detach (`P5-T57`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub conservation_checks: Vec<ConservationCheck>,
}

// ============================================================================
// CFL Estimation & Mass Matrix Assembly
// ============================================================================

/// Estimates the explicit Courant–Friedrichs–Lewy (CFL) critical time step
/// $\Delta t_{\text{CFL}} = h_{\min} / c_d$ where $c_d = \sqrt{\frac{E(1-\nu)}{\rho(1+\nu)(1-2\nu)}}$
/// is the elastic dilatational (P-wave) speed.
pub fn estimate_cfl_critical_dt(
    mesh: &TetrahedralMesh,
    youngs_modulus_pa: f64,
    poissons_ratio: f64,
    density_kg_m3: f64,
) -> f64 {
    if mesh.is_empty() || youngs_modulus_pa <= 0.0 || density_kg_m3 <= 0.0 {
        return 1e-6;
    }
    let nu = poissons_ratio.clamp(0.0, 0.499);
    let c_d = ((youngs_modulus_pa * (1.0 - nu))
        / (density_kg_m3 * (1.0 + nu) * (1.0 - 2.0 * nu)))
        .sqrt();
    if !c_d.is_finite() || c_d <= 0.0 {
        return 1e-6;
    }

    let mut h_min = f64::INFINITY;
    let corners_iter: Vec<[usize; 4]> = if mesh.is_tet10() {
        mesh.tet10_elements
            .iter()
            .map(|n| [n[0], n[1], n[2], n[3]])
            .collect()
    } else {
        mesh.elements.iter().map(|e| e.node_indices).collect()
    };

    for [i0, i1, i2, i3] in corners_iter {
        let p = [
            Vector3::from(mesh.nodes[i0].position),
            Vector3::from(mesh.nodes[i1].position),
            Vector3::from(mesh.nodes[i2].position),
            Vector3::from(mesh.nodes[i3].position),
        ];
        // Shortest edge length in the tetrahedron
        for a in 0..4 {
            for b in (a + 1)..4 {
                let len = (p[b] - p[a]).norm();
                if len > 1e-12 {
                    h_min = h_min.min(len);
                }
            }
        }
    }
    if !h_min.is_finite() {
        return 1e-6;
    }
    // Quadratic TET10 has mid-edge nodes halving effective nodal spacing
    let h_eff = if mesh.is_tet10() { 0.5 * h_min } else { h_min };
    h_eff / c_d
}

/// Exact dimensionless consistent mass matrix coefficients for the 10-node tetrahedron (`TET10`):
/// $M^e_{ab} = \rho V_e \cdot \text{TET10\_MASS\_COEFF}[a][b] \cdot I_3$.
///
/// Exact analytical integration of $6 \int_{\hat{T}} N_a N_b \, d\hat{V}$:
/// - corner–same corner: `6/420`
/// - corner–other corner: `1/420`
/// - corner–adjacent edge: `-4/420`
/// - corner–opposite edge: `-6/420`
/// - edge–same edge: `32/420`
/// - edge–adjacent edge: `16/420`
/// - edge–opposite edge: `8/420`
fn tet10_consistent_mass_scalar(a: usize, b: usize) -> f64 {
    const EDGE_NODES: [(usize, usize); 6] = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];
    if a < 4 && b < 4 {
        if a == b {
            6.0 / 420.0
        } else {
            1.0 / 420.0
        }
    } else if a < 4 && b >= 4 {
        let (e0, e1) = EDGE_NODES[b - 4];
        if a == e0 || a == e1 {
            -4.0 / 420.0
        } else {
            -6.0 / 420.0
        }
    } else if a >= 4 && b < 4 {
        let (e0, e1) = EDGE_NODES[a - 4];
        if b == e0 || b == e1 {
            -4.0 / 420.0
        } else {
            -6.0 / 420.0
        }
    } else if a == b {
        32.0 / 420.0
    } else {
        let (a0, a1) = EDGE_NODES[a - 4];
        let (b0, b1) = EDGE_NODES[b - 4];
        if a0 == b0 || a0 == b1 || a1 == b0 || a1 == b1 {
            16.0 / 420.0
        } else {
            8.0 / 420.0
        }
    }
}

/// Assembles the full-DOF global mass matrix $\mathbf{M}$ (size `3 * num_nodes`) for `TET4` elements.
/// Inactive elements (where `active_elements[e] == false`) contribute zero mass.
pub fn assemble_mass_matrix_tet4(
    num_nodes: usize,
    elements: &[Tet4Element],
    density_kg_m3: f64,
    kind: MassMatrixKind,
    active_elements: Option<&[bool]>,
) -> CsrMatrix {
    let total_dofs = num_nodes * 3;
    let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::with_capacity(24); total_dofs];

    for (e_idx, elem) in elements.iter().enumerate() {
        if active_elements.is_some_and(|m| !m.get(e_idx).copied().unwrap_or(true)) {
            continue;
        }
        let elem_mass = density_kg_m3 * elem.volume;
        match kind {
            MassMatrixKind::Lumped => {
                let m_node = 0.25 * elem_mass;
                for &nid in &elem.node_indices {
                    let d0 = 3 * nid;
                    rows[d0].push((d0, m_node));
                    rows[d0 + 1].push((d0 + 1, m_node));
                    rows[d0 + 2].push((d0 + 2, m_node));
                }
            }
            MassMatrixKind::Consistent => {
                let base = elem_mass / 20.0;
                for (li, &ni) in elem.node_indices.iter().enumerate() {
                    let di = 3 * ni;
                    for (lj, &nj) in elem.node_indices.iter().enumerate() {
                        let dj = 3 * nj;
                        let val = if li == lj { 2.0 * base } else { base };
                        rows[di].push((dj, val));
                        rows[di + 1].push((dj + 1, val));
                        rows[di + 2].push((dj + 2, val));
                    }
                }
            }
        }
    }

    CsrMatrix::from_row_entries(total_dofs, total_dofs, rows)
}

/// Assembles the full-DOF global mass matrix $\mathbf{M}$ (size `3 * num_nodes`) for `TET10` elements
/// (exact quadratic consistent mass or strictly positive HRZ lumped mass).
pub fn assemble_mass_matrix_tet10(
    num_nodes: usize,
    elements: &[Tet10Element],
    density_kg_m3: f64,
    kind: MassMatrixKind,
    active_elements: Option<&[bool]>,
) -> CsrMatrix {
    let total_dofs = num_nodes * 3;
    let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::with_capacity(48); total_dofs];

    for (e_idx, elem) in elements.iter().enumerate() {
        if active_elements.is_some_and(|m| !m.get(e_idx).copied().unwrap_or(true)) {
            continue;
        }
        let elem_vol: f64 = elem.gauss_weights.iter().sum();
        let elem_mass = density_kg_m3 * elem_vol;
        match kind {
            MassMatrixKind::Lumped => {
                for (li, &nid) in elem.node_indices.iter().enumerate() {
                    let m_node = elem_mass * tet10_hrz_lumped_fraction(li);
                    let d0 = 3 * nid;
                    rows[d0].push((d0, m_node));
                    rows[d0 + 1].push((d0 + 1, m_node));
                    rows[d0 + 2].push((d0 + 2, m_node));
                }
            }
            MassMatrixKind::Consistent => {
                for (li, &ni) in elem.node_indices.iter().enumerate() {
                    let di = 3 * ni;
                    for (lj, &nj) in elem.node_indices.iter().enumerate() {
                        let coeff = tet10_consistent_mass_scalar(li, lj);
                        let val = elem_mass * coeff;
                        let dj = 3 * nj;
                        rows[di].push((dj, val));
                        rows[di + 1].push((dj + 1, val));
                        rows[di + 2].push((dj + 2, val));
                    }
                }
            }
        }
    }

    CsrMatrix::from_row_entries(total_dofs, total_dofs, rows)
}

// ============================================================================
// Internal Dynamic Body Runtime State
// ============================================================================

enum DynamicElements {
    Tet4(Vec<Tet4Element>),
    Tet10(Vec<Tet10Element>),
}

impl DynamicElements {
    fn from_mesh(mesh: &TetrahedralMesh) -> Result<Self, FeaError> {
        if mesh.is_empty() {
            return Err(FeaError::EmptyMesh);
        }
        if mesh.is_tet10() {
            let mut elems = Vec::with_capacity(mesh.tet10_elements.len());
            for (id, &node_indices) in mesh.tet10_elements.iter().enumerate() {
                let mut pos = [[0.0; 3]; 10];
                for (k, &nid) in node_indices.iter().enumerate() {
                    pos[k] = mesh.nodes[nid].position;
                }
                elems.push(Tet10Element::new(id, node_indices, pos)?);
            }
            Ok(Self::Tet10(elems))
        } else {
            let mut elems = Vec::with_capacity(mesh.elements.len());
            for e in &mesh.elements {
                let p = [
                    mesh.nodes[e.node_indices[0]].position,
                    mesh.nodes[e.node_indices[1]].position,
                    mesh.nodes[e.node_indices[2]].position,
                    mesh.nodes[e.node_indices[3]].position,
                ];
                elems.push(Tet4Element::new(e.id, e.node_indices, p)?);
            }
            Ok(Self::Tet4(elems))
        }
    }

    fn element_count(&self) -> usize {
        match self {
            Self::Tet4(v) => v.len(),
            Self::Tet10(v) => v.len(),
        }
    }

    fn gp_count(&self) -> usize {
        match self {
            Self::Tet4(v) => v.len(),
            Self::Tet10(v) => v.len() * 4,
        }
    }

    fn element_volumes(&self) -> Vec<f64> {
        match self {
            Self::Tet4(v) => v.iter().map(|e| e.volume).collect(),
            Self::Tet10(v) => v.iter().map(|e| e.gauss_weights.iter().sum()).collect(),
        }
    }

    fn assemble_mass(
        &self,
        num_nodes: usize,
        density: f64,
        kind: MassMatrixKind,
        active: &[bool],
    ) -> CsrMatrix {
        match self {
            Self::Tet4(v) => {
                assemble_mass_matrix_tet4(num_nodes, v, density, kind, Some(active))
            }
            Self::Tet10(v) => {
                assemble_mass_matrix_tet10(num_nodes, v, density, kind, Some(active))
            }
        }
    }
}

/// Coordinate-axis alignment helper for frictionless prismatic platens (`lock_transverse == false`).
fn aligned_coordinate_axis(axis: [f64; 3]) -> Option<(usize, f64)> {
    let eps = 1e-9;
    let ax = axis[0].abs();
    let ay = axis[1].abs();
    let az = axis[2].abs();
    if ax > 1.0 - eps && ay < eps && az < eps {
        Some((0, axis[0].signum()))
    } else if ay > 1.0 - eps && ax < eps && az < eps {
        Some((1, axis[1].signum()))
    } else if az > 1.0 - eps && ax < eps && ay < eps {
        Some((2, axis[2].signum()))
    } else {
        None
    }
}

/// Exact Rodrigues finite rotation of vector `r` by angle `theta` around unit `axis`.
#[inline]
fn rodrigues_rotate(axis: Vector3<f64>, theta: f64, r: Vector3<f64>) -> Vector3<f64> {
    if theta.abs() < 1e-15 {
        return r;
    }
    let (s, c) = theta.sin_cos();
    r * c + axis.cross(&r) * s + axis * (axis.dot(&r) * (1.0 - c))
}

/// Evaluates a prescribed constant-velocity law with optional $C^2$ cosine startup ramp and travel limits.
/// Returns `(q, q_dot, q_ddot)`.
fn eval_prescribed_velocity_law(
    t: f64,
    v_target: f64,
    q0: f64,
    ramp_duration_s: f64,
    limits: Option<[f64; 2]>,
) -> (f64, f64, f64) {
    let t = t.max(0.0);
    let (mut q, mut v, mut a) = if ramp_duration_s > 1e-12 {
        let tr = ramp_duration_s;
        if t < tr {
            let phase = std::f64::consts::PI * t / tr;
            let q_val = q0 + 0.5 * v_target * (t - (tr / std::f64::consts::PI) * phase.sin());
            let v_val = 0.5 * v_target * (1.0 - phase.cos());
            let a_val = 0.5 * v_target * (std::f64::consts::PI / tr) * phase.sin();
            (q_val, v_val, a_val)
        } else {
            let q_val = q0 + v_target * (t - 0.5 * tr);
            (q_val, v_target, 0.0)
        }
    } else {
        (q0 + v_target * t, v_target, 0.0)
    };

    if let Some([lo, hi]) = limits {
        let (lo, hi) = if lo <= hi { (lo, hi) } else { (hi, lo) };
        if q < lo {
            q = lo;
            if v < 0.0 {
                v = 0.0;
                a = 0.0;
            }
        } else if q > hi {
            q = hi;
            if v > 0.0 {
                v = 0.0;
                a = 0.0;
            }
        }
    }
    (q, v, a)
}

/// Evaluates ramped motor target velocity at time `t`.
#[inline]
fn eval_ramped_motor_velocity(t: f64, v_target: f64, ramp_duration_s: f64) -> f64 {
    if ramp_duration_s > 1e-12 && t < ramp_duration_s {
        let phase = std::f64::consts::PI * t.max(0.0) / ramp_duration_s;
        0.5 * v_target * (1.0 - phase.cos())
    } else {
        v_target
    }
}

#[derive(Debug, Clone, Copy)]
enum ResolvedDynamicHubKind {
    Revolute {
        pivot: [f64; 3],
        axis: [f64; 3],
        drive: DynamicRevoluteDrive,
    },
    Prismatic {
        axis: [f64; 3],
        drive: DynamicPrismaticDrive,
        lock_transverse: bool,
    },
    Fixed,
}

#[derive(Debug, Clone)]
struct ResolvedDynamicHub {
    name: String,
    node_ids: Vec<usize>,
    kind: ResolvedDynamicHubKind,
    q: f64,
    q_dot: f64,
    q_ddot: f64,
    q_effort_prev: f64,
    /// Whole-body effective rotational inertia (kg·m²) or mass (kg) about this hub axis.
    body_inertia_est: f64,
}

impl ResolvedDynamicHub {
    fn from_spec(
        spec: &DynamicHubCoupling,
        mesh: &TetrahedralMesh,
        fallback_idx: usize,
    ) -> Result<Self, FeaError> {
        match spec {
            DynamicHubCoupling::Revolute {
                name,
                pivot,
                axis,
                selector,
                drive,
            } => {
                let node_ids = selector.resolve_nodes(mesh)?;
                let a_raw = Vector3::from(*axis);
                let a_norm = a_raw.norm();
                if a_norm <= 1e-12 {
                    return Err(FeaError::General(
                        "Dynamic Revolute hub axis must have non-zero length".to_string(),
                    ));
                }
                let unit_a = a_raw / a_norm;
                let (q0, v0, a0) = match *drive {
                    DynamicRevoluteDrive::PrescribedVelocity {
                        angular_velocity_rad_s,
                        initial_angle_rad,
                        ramp_duration_s,
                        limits,
                    } => eval_prescribed_velocity_law(
                        0.0,
                        angular_velocity_rad_s,
                        initial_angle_rad,
                        ramp_duration_s,
                        limits,
                    ),
                    DynamicRevoluteDrive::Motor { .. } | DynamicRevoluteDrive::FreeTorque { .. } => {
                        (0.0, 0.0, 0.0)
                    }
                };
                Ok(Self {
                    name: name
                        .clone()
                        .unwrap_or_else(|| format!("revolute_hub_{fallback_idx}")),
                    node_ids,
                    kind: ResolvedDynamicHubKind::Revolute {
                        pivot: *pivot,
                        axis: [unit_a.x, unit_a.y, unit_a.z],
                        drive: *drive,
                    },
                    q: q0,
                    q_dot: v0,
                    q_ddot: a0,
                    q_effort_prev: 0.0,
                    body_inertia_est: 1e-4,
                })
            }
            DynamicHubCoupling::Prismatic {
                name,
                axis,
                selector,
                drive,
                lock_transverse,
            } => {
                let node_ids = selector.resolve_nodes(mesh)?;
                let a_raw = Vector3::from(*axis);
                let a_norm = a_raw.norm();
                if a_norm <= 1e-12 {
                    return Err(FeaError::General(
                        "Dynamic Prismatic hub axis must have non-zero length".to_string(),
                    ));
                }
                let unit_a = a_raw / a_norm;
                let (q0, v0, a0) = match *drive {
                    DynamicPrismaticDrive::PrescribedVelocity {
                        velocity_m_s,
                        initial_displacement_m,
                        ramp_duration_s,
                        limits,
                    } => eval_prescribed_velocity_law(
                        0.0,
                        velocity_m_s,
                        initial_displacement_m,
                        ramp_duration_s,
                        limits,
                    ),
                    DynamicPrismaticDrive::Motor { .. }
                    | DynamicPrismaticDrive::FreeForce { .. } => (0.0, 0.0, 0.0),
                };
                Ok(Self {
                    name: name
                        .clone()
                        .unwrap_or_else(|| format!("prismatic_hub_{fallback_idx}")),
                    node_ids,
                    kind: ResolvedDynamicHubKind::Prismatic {
                        axis: [unit_a.x, unit_a.y, unit_a.z],
                        drive: *drive,
                        lock_transverse: *lock_transverse,
                    },
                    q: q0,
                    q_dot: v0,
                    q_ddot: a0,
                    q_effort_prev: 0.0,
                    body_inertia_est: 1.0,
                })
            }
            DynamicHubCoupling::Fixed { name, selector } => {
                let node_ids = selector.resolve_nodes(mesh)?;
                Ok(Self {
                    name: name
                        .clone()
                        .unwrap_or_else(|| format!("fixed_hub_{fallback_idx}")),
                    node_ids,
                    kind: ResolvedDynamicHubKind::Fixed,
                    q: 0.0,
                    q_dot: 0.0,
                    q_ddot: 0.0,
                    q_effort_prev: 0.0,
                    body_inertia_est: 1.0,
                })
            }
        }
    }

    #[inline]
    fn is_pilot(&self) -> bool {
        matches!(
            self.kind,
            ResolvedDynamicHubKind::Revolute {
                drive: DynamicRevoluteDrive::Motor { .. } | DynamicRevoluteDrive::FreeTorque { .. },
                ..
            } | ResolvedDynamicHubKind::Prismatic {
                drive: DynamicPrismaticDrive::Motor { .. } | DynamicPrismaticDrive::FreeForce { .. },
                ..
            }
        )
    }

    #[inline]
    fn kind_str(&self) -> &'static str {
        match self.kind {
            ResolvedDynamicHubKind::Revolute { .. } => "revolute",
            ResolvedDynamicHubKind::Prismatic { .. } => "prismatic",
            ResolvedDynamicHubKind::Fixed => "fixed",
        }
    }

    /// Evaluates prescribed kinematics `(q, q_dot, q_ddot)` at time `t` for non-pilot hubs.
    fn prescribed_kinematics_at(&self, t: f64) -> (f64, f64, f64) {
        match self.kind {
            ResolvedDynamicHubKind::Revolute {
                drive:
                    DynamicRevoluteDrive::PrescribedVelocity {
                        angular_velocity_rad_s,
                        initial_angle_rad,
                        ramp_duration_s,
                        limits,
                    },
                ..
            } => eval_prescribed_velocity_law(
                t,
                angular_velocity_rad_s,
                initial_angle_rad,
                ramp_duration_s,
                limits,
            ),
            ResolvedDynamicHubKind::Prismatic {
                drive:
                    DynamicPrismaticDrive::PrescribedVelocity {
                        velocity_m_s,
                        initial_displacement_m,
                        ramp_duration_s,
                        limits,
                    },
                ..
            } => eval_prescribed_velocity_law(
                t,
                velocity_m_s,
                initial_displacement_m,
                ramp_duration_s,
                limits,
            ),
            _ => (0.0, 0.0, 0.0),
        }
    }

    /// Evaluates scalar pilot generalized effort `Q(q, q_dot, t)` and positive semi-definite
    /// Newton tangent stiffness `(-dQ/dq) = dQ_dq_stiff + c1 * dQ_dqdot_damp` for pilot hubs.
    fn eval_pilot_effort_and_tangent(
        &self,
        q: f64,
        q_dot: f64,
        t: f64,
        c1: f64,
        dt_ref: f64,
    ) -> (f64, f64) {
        let mut q_eff = 0.0_f64;
        let mut k_tang = 0.0_f64;
        let inertia = self.body_inertia_est.max(1e-9);
        let dt_safe = dt_ref.max(1e-6);

        let limits = match self.kind {
            ResolvedDynamicHubKind::Revolute {
                drive:
                    DynamicRevoluteDrive::Motor {
                        target_velocity_rad_s,
                        max_torque_nm,
                        velocity_gain_nm_s_per_rad,
                        ramp_duration_s,
                        limits,
                    },
                ..
            } => {
                let v_ref = eval_ramped_motor_velocity(t, target_velocity_rad_s, ramp_duration_s);
                let e_max = max_torque_nm.max(0.0);
                if e_max > 1e-15 {
                    let c_m = if velocity_gain_nm_s_per_rad > 0.0 {
                        velocity_gain_nm_s_per_rad
                    } else {
                        let g_inertia = inertia / (2.0 * dt_safe).max(5e-4);
                        let g_torque = e_max / (0.12 * target_velocity_rad_s.abs()).max(0.25);
                        g_inertia.max(g_torque)
                    };
                    let err = v_ref - q_dot;
                    let ratio = (c_m * err) / e_max;
                    let s = (1.0 + ratio * ratio).sqrt();
                    q_eff += (c_m * err) / s;
                    // Exact analytical derivative d(-Q)/d(q_dot) = c_m / (1 + ratio^2)^(3/2) > 0;
                    // HHT-alpha inertial mass c0 * I_zz guarantees positive definiteness even at saturation.
                    let d_exact = c_m / (s * s * s);
                    k_tang += c1 * d_exact;
                }
                limits
            }
            ResolvedDynamicHubKind::Revolute {
                drive:
                    DynamicRevoluteDrive::FreeTorque {
                        applied_torque_nm,
                        viscous_damping_nm_s_per_rad,
                        torsional_stiffness_nm_per_rad,
                        reference_angle_rad,
                        limits,
                    },
                ..
            } => {
                let c_d = viscous_damping_nm_s_per_rad.max(0.0);
                let k_s = torsional_stiffness_nm_per_rad.max(0.0);
                q_eff += applied_torque_nm - c_d * q_dot - k_s * (q - reference_angle_rad);
                k_tang += c1 * c_d + k_s;
                limits
            }
            ResolvedDynamicHubKind::Prismatic {
                drive:
                    DynamicPrismaticDrive::Motor {
                        target_velocity_m_s,
                        max_force_n,
                        velocity_gain_n_s_per_m,
                        ramp_duration_s,
                        limits,
                    },
                ..
            } => {
                let v_ref = eval_ramped_motor_velocity(t, target_velocity_m_s, ramp_duration_s);
                let e_max = max_force_n.max(0.0);
                if e_max > 1e-15 {
                    let c_m = if velocity_gain_n_s_per_m > 0.0 {
                        velocity_gain_n_s_per_m
                    } else {
                        let g_mass = inertia / (2.0 * dt_safe).max(5e-4);
                        let g_force = e_max / (0.12 * target_velocity_m_s.abs()).max(0.05);
                        g_mass.max(g_force)
                    };
                    let err = v_ref - q_dot;
                    let ratio = (c_m * err) / e_max;
                    let s = (1.0 + ratio * ratio).sqrt();
                    q_eff += (c_m * err) / s;
                    let d_exact = c_m / (s * s * s);
                    k_tang += c1 * d_exact;
                }
                limits
            }
            ResolvedDynamicHubKind::Prismatic {
                drive:
                    DynamicPrismaticDrive::FreeForce {
                        applied_force_n,
                        viscous_damping_n_s_per_m,
                        axial_stiffness_n_per_m,
                        reference_disp_m,
                        limits,
                    },
                ..
            } => {
                let c_d = viscous_damping_n_s_per_m.max(0.0);
                let k_s = axial_stiffness_n_per_m.max(0.0);
                q_eff += applied_force_n - c_d * q_dot - k_s * (q - reference_disp_m);
                k_tang += c1 * c_d + k_s;
                limits
            }
            _ => None,
        };

        if let Some([lo, hi]) = limits {
            let (lo, hi) = if lo <= hi { (lo, hi) } else { (hi, lo) };
            let k_lim = (1e3 * inertia / (dt_safe * dt_safe)).max(1e4);
            if q < lo {
                q_eff += k_lim * (lo - q);
                k_tang += k_lim;
            } else if q > hi {
                q_eff += k_lim * (hi - q);
                k_tang += k_lim;
            }
        }

        (q_eff, k_tang)
    }

    /// Applies exact hub kinematics `(q, q_dot, q_ddot)` onto this hub's coupled nodes in `u, v, a`.
    #[allow(clippy::too_many_arguments)]
    fn apply_kinematics_to_nodes(
        &self,
        mesh: &TetrahedralMesh,
        active_nodes: &[bool],
        q: f64,
        q_dot: f64,
        q_ddot: f64,
        u: &mut [f64],
        v: &mut [f64],
        a: &mut [f64],
    ) {
        match self.kind {
            ResolvedDynamicHubKind::Revolute { pivot, axis, .. } => {
                let p0 = Vector3::from(pivot);
                let ax = Vector3::from(axis);
                for &nid in &self.node_ids {
                    if !active_nodes.get(nid).copied().unwrap_or(false) {
                        continue;
                    }
                    let r0 = Vector3::from(mesh.nodes[nid].position) - p0;
                    let r_rot = rodrigues_rotate(ax, q, r0);
                    let u_i = r_rot - r0;
                    let t_i = ax.cross(&r_rot);
                    let v_i = t_i * q_dot;
                    let a_i = t_i * q_ddot + ax.cross(&t_i) * (q_dot * q_dot);
                    let d0 = 3 * nid;
                    u[d0] = u_i.x;
                    u[d0 + 1] = u_i.y;
                    u[d0 + 2] = u_i.z;
                    v[d0] = v_i.x;
                    v[d0 + 1] = v_i.y;
                    v[d0 + 2] = v_i.z;
                    a[d0] = a_i.x;
                    a[d0 + 1] = a_i.y;
                    a[d0 + 2] = a_i.z;
                }
            }
            ResolvedDynamicHubKind::Prismatic {
                axis,
                lock_transverse,
                ..
            } => {
                if !lock_transverse {
                    if let Some((comp, sign)) = aligned_coordinate_axis(axis) {
                        for &nid in &self.node_ids {
                            if !active_nodes.get(nid).copied().unwrap_or(false) {
                                continue;
                            }
                            let d = 3 * nid + comp;
                            u[d] = sign * q;
                            v[d] = sign * q_dot;
                            a[d] = sign * q_ddot;
                        }
                        return;
                    }
                }
                for &nid in &self.node_ids {
                    if !active_nodes.get(nid).copied().unwrap_or(false) {
                        continue;
                    }
                    let d0 = 3 * nid;
                    for (comp, &ax_c) in axis.iter().enumerate() {
                        u[d0 + comp] = ax_c * q;
                        v[d0 + comp] = ax_c * q_dot;
                        a[d0 + comp] = ax_c * q_ddot;
                    }
                }
            }
            ResolvedDynamicHubKind::Fixed => {
                for &nid in &self.node_ids {
                    if !active_nodes.get(nid).copied().unwrap_or(false) {
                        continue;
                    }
                    let d0 = 3 * nid;
                    u[d0] = 0.0;
                    u[d0 + 1] = 0.0;
                    u[d0 + 2] = 0.0;
                    v[d0] = 0.0;
                    v[d0 + 1] = 0.0;
                    v[d0 + 2] = 0.0;
                    a[d0] = 0.0;
                    a[d0 + 1] = 0.0;
                    a[d0 + 2] = 0.0;
                }
            }
        }
    }
}

/// Reduced-system mapping for each full nodal DOF in HHT-α (`P5-T14`).
#[derive(Debug, Clone, Copy)]
enum DynDofMap {
    /// Independent free nodal DOF mapped with unit weight.
    Free(usize),
    /// Hub node DOF kinematically coupled to a scalar pilot DOF with tangent weight `weight`.
    Coupled { reduced_idx: usize, weight: f64 },
    /// Fixed or prescribed-motion DOF (eliminated from the linear solve).
    Fixed,
}

impl DynDofMap {
    #[inline]
    fn reduced_and_weight(self) -> Option<(usize, f64)> {
        match self {
            Self::Free(idx) => Some((idx, 1.0)),
            Self::Coupled {
                reduced_idx,
                weight,
            } => Some((reduced_idx, weight)),
            Self::Fixed => None,
        }
    }
}

struct BodyRuntime {
    body_idx: usize,
    part_id: String,
    mesh: TetrahedralMesh,
    elements: DynamicElements,
    element_volumes: Vec<f64>,
    material: J2MaterialParams,
    density_kg_m3: f64,
    boundary: ResolvedBoundary,
    hubs: Vec<ResolvedDynamicHub>,
    gravity: [f64; 3],
    force_curve: TimeForceCurve,
    damage_params: Option<DamageMaterialParams>,
    fracture_topology_mode: FractureTopologyMode,
    anchored_nodes: HashSet<usize>,
    surface: DeformedSurfaceMesh,
    /// Full-DOF mass matrix $\mathbf{M}$ (rebuilt only when topology/erosion changes).
    mass_matrix: CsrMatrix,
    /// Full-DOF initial elastic stiffness $\mathbf{K}_0$ (assembled only when $c_K > 0$).
    rayleigh_k0: Option<CsrMatrix>,
    /// Nodal gravity body force vector $\mathbf{M} \mathbf{g}$ (full DOFs).
    gravity_force: Vec<f64>,
    // Time-marching state (full DOFs)
    u: Vec<f64>,
    v: Vec<f64>,
    a: Vec<f64>,
    f_int_prev: Vec<f64>,
    f_ext_prev: Vec<f64>,
    gp_states: Vec<GaussPointState>,
    gp_rotations: Vec<[[f64; 3]; 3]>,
    damage_states: Vec<ElementDamageState>,
    active_elements: Vec<bool>,
    active_nodes: Vec<bool>,
    eroded_elements: Vec<usize>,
    split_faces: HashSet<(usize, usize)>,
    crack_pairs: Vec<CrackFacePair>,
    crack_stencils: Vec<CrackSelfContactStencil>,
    last_crack_self_penetration_m: f64,
    last_crack_self_contact_force_n: f64,
    plastic_yield_logged: bool,
    crack_init_logged: bool,
    cumulative_fracture_energy_j: f64,
    next_fragment_counter: usize,
}

#[derive(Clone)]
struct BodyCheckpoint {
    u: Vec<f64>,
    v: Vec<f64>,
    a: Vec<f64>,
    f_int_prev: Vec<f64>,
    f_ext_prev: Vec<f64>,
    gp_states: Vec<GaussPointState>,
    gp_rotations: Vec<[[f64; 3]; 3]>,
    damage_states: Vec<ElementDamageState>,
    active_elements: Vec<bool>,
    active_nodes: Vec<bool>,
    eroded_elements: Vec<usize>,
    cumulative_fracture_energy_j: f64,
    hub_states: Vec<(f64, f64, f64, f64)>,
    crack_stencil_state: Vec<(f64, Vector3<f64>, f64, f64)>,
    last_crack_self_penetration_m: f64,
    last_crack_self_contact_force_n: f64,
}

impl BodyRuntime {
    fn checkpoint(&self) -> BodyCheckpoint {
        BodyCheckpoint {
            u: self.u.clone(),
            v: self.v.clone(),
            a: self.a.clone(),
            f_int_prev: self.f_int_prev.clone(),
            f_ext_prev: self.f_ext_prev.clone(),
            gp_states: self.gp_states.clone(),
            gp_rotations: self.gp_rotations.clone(),
            damage_states: self.damage_states.clone(),
            active_elements: self.active_elements.clone(),
            active_nodes: self.active_nodes.clone(),
            eroded_elements: self.eroded_elements.clone(),
            cumulative_fracture_energy_j: self.cumulative_fracture_energy_j,
            hub_states: self
                .hubs
                .iter()
                .map(|h| (h.q, h.q_dot, h.q_ddot, h.q_effort_prev))
                .collect(),
            crack_stencil_state: self
                .crack_stencils
                .iter()
                .map(|st| (st.lambda_n, st.lambda_t, st.eps_n, st.eps_t))
                .collect(),
            last_crack_self_penetration_m: self.last_crack_self_penetration_m,
            last_crack_self_contact_force_n: self.last_crack_self_contact_force_n,
        }
    }

    fn checkpoint_into(&self, cp: &mut BodyCheckpoint) {
        cp.u.resize(self.u.len(), 0.0);
        cp.u.copy_from_slice(&self.u);
        cp.v.resize(self.v.len(), 0.0);
        cp.v.copy_from_slice(&self.v);
        cp.a.resize(self.a.len(), 0.0);
        cp.a.copy_from_slice(&self.a);
        cp.f_int_prev.resize(self.f_int_prev.len(), 0.0);
        cp.f_int_prev.copy_from_slice(&self.f_int_prev);
        cp.f_ext_prev.resize(self.f_ext_prev.len(), 0.0);
        cp.f_ext_prev.copy_from_slice(&self.f_ext_prev);
        cp.gp_states.resize(self.gp_states.len(), GaussPointState::default());
        cp.gp_states.copy_from_slice(&self.gp_states);
        cp.gp_rotations.resize(self.gp_rotations.len(), [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        cp.gp_rotations.copy_from_slice(&self.gp_rotations);
        cp.damage_states.resize(self.damage_states.len(), ElementDamageState::default());
        cp.damage_states.copy_from_slice(&self.damage_states);
        cp.active_elements.resize(self.active_elements.len(), true);
        cp.active_elements.copy_from_slice(&self.active_elements);
        cp.active_nodes.resize(self.active_nodes.len(), true);
        cp.active_nodes.copy_from_slice(&self.active_nodes);
        cp.eroded_elements.clear();
        cp.eroded_elements.extend_from_slice(&self.eroded_elements);
        cp.cumulative_fracture_energy_j = self.cumulative_fracture_energy_j;
        cp.hub_states.clear();
        for h in &self.hubs {
            cp.hub_states.push((h.q, h.q_dot, h.q_ddot, h.q_effort_prev));
        }
        cp.crack_stencil_state.clear();
        for st in &self.crack_stencils {
            cp.crack_stencil_state
                .push((st.lambda_n, st.lambda_t, st.eps_n, st.eps_t));
        }
        cp.last_crack_self_penetration_m = self.last_crack_self_penetration_m;
        cp.last_crack_self_contact_force_n = self.last_crack_self_contact_force_n;
    }

    fn restore(&mut self, cp: &BodyCheckpoint, mass_kind: MassMatrixKind, has_contacts: bool) {
        let topo_changed = self.active_elements != cp.active_elements;
        self.u = cp.u.clone();
        self.v = cp.v.clone();
        self.a = cp.a.clone();
        self.f_int_prev = cp.f_int_prev.clone();
        self.f_ext_prev = cp.f_ext_prev.clone();
        self.gp_states = cp.gp_states.clone();
        self.gp_rotations = cp.gp_rotations.clone();
        self.damage_states = cp.damage_states.clone();
        self.active_elements = cp.active_elements.clone();
        self.active_nodes = cp.active_nodes.clone();
        self.eroded_elements = cp.eroded_elements.clone();
        self.cumulative_fracture_energy_j = cp.cumulative_fracture_energy_j;
        for (h, &(q, qd, qdd, qe)) in self.hubs.iter_mut().zip(cp.hub_states.iter()) {
            h.q = q;
            h.q_dot = qd;
            h.q_ddot = qdd;
            h.q_effort_prev = qe;
        }
        for (st, &(ln, lt, en, et)) in self
            .crack_stencils
            .iter_mut()
            .zip(cp.crack_stencil_state.iter())
        {
            st.lambda_n = ln;
            st.lambda_t = lt;
            st.eps_n = en;
            st.eps_t = et;
        }
        self.last_crack_self_penetration_m = cp.last_crack_self_penetration_m;
        self.last_crack_self_contact_force_n = cp.last_crack_self_contact_force_n;
        if topo_changed {
            self.rebuild_mass_and_gravity(mass_kind);
            if has_contacts {
                self.surface = DeformedSurfaceMesh::from_tetra_mesh_filtered(
                    &self.mesh,
                    Some(&self.active_elements),
                );
            }
        }
        if has_contacts {
            self.surface.update_from_displacements(&self.mesh, &self.u);
        }
    }

    fn update_hub_inertia_estimates(&mut self) {
        let n = self.mesh.node_count();
        for hub in &mut self.hubs {
            match hub.kind {
                ResolvedDynamicHubKind::Revolute { pivot, axis, .. } => {
                    let p0 = Vector3::from(pivot);
                    let ax = Vector3::from(axis);
                    let mut t_vec = vec![0.0; n * 3];
                    for i in 0..n {
                        if !self.active_nodes[i] {
                            continue;
                        }
                        let r0 = Vector3::from(self.mesh.nodes[i].position) - p0;
                        let t_i = ax.cross(&r0);
                        t_vec[3 * i] = t_i.x;
                        t_vec[3 * i + 1] = t_i.y;
                        t_vec[3 * i + 2] = t_i.z;
                    }
                    let mut mt = vec![0.0; n * 3];
                    self.mass_matrix.spmv(&t_vec, &mut mt);
                    hub.body_inertia_est = dot_slice(&t_vec, &mt).max(1e-9);
                }
                ResolvedDynamicHubKind::Prismatic { axis, .. } => {
                    let mut e_vec = vec![0.0; n * 3];
                    for i in 0..n {
                        if !self.active_nodes[i] {
                            continue;
                        }
                        e_vec[3 * i] = axis[0];
                        e_vec[3 * i + 1] = axis[1];
                        e_vec[3 * i + 2] = axis[2];
                    }
                    let mut me = vec![0.0; n * 3];
                    self.mass_matrix.spmv(&e_vec, &mut me);
                    hub.body_inertia_est = dot_slice(&e_vec, &me).max(1e-9);
                }
                ResolvedDynamicHubKind::Fixed => {
                    hub.body_inertia_est = 1.0;
                }
            }
        }
    }

    fn recompute_active_nodes(&mut self) {
        let mut mask = vec![false; self.mesh.node_count()];
        if self.mesh.is_tet10() {
            for (e_idx, nodes) in self.mesh.tet10_elements.iter().enumerate() {
                if self.active_elements[e_idx] {
                    for &nid in nodes {
                        mask[nid] = true;
                    }
                }
            }
        } else {
            for (e_idx, elem) in self.mesh.elements.iter().enumerate() {
                if self.active_elements[e_idx] {
                    for &nid in &elem.node_indices {
                        mask[nid] = true;
                    }
                }
            }
        }
        self.active_nodes = mask;
    }

    fn rebuild_mass_and_gravity(&mut self, mass_kind: MassMatrixKind) {
        self.mass_matrix = self.elements.assemble_mass(
            self.mesh.node_count(),
            self.density_kg_m3,
            mass_kind,
            &self.active_elements,
        );
        let n = self.mesh.node_count();
        let mut g_vec = vec![0.0; n * 3];
        if self.gravity[0] != 0.0 || self.gravity[1] != 0.0 || self.gravity[2] != 0.0 {
            for i in 0..n {
                g_vec[3 * i] = self.gravity[0];
                g_vec[3 * i + 1] = self.gravity[1];
                g_vec[3 * i + 2] = self.gravity[2];
            }
            let mut fg = vec![0.0; n * 3];
            self.mass_matrix.spmv(&g_vec, &mut fg);
            self.gravity_force = fg;
        } else {
            self.gravity_force = vec![0.0; n * 3];
        }
    }

    fn rebuild_rayleigh_k0(&mut self, options: &HhtOptions) -> Result<(), FeaError> {
        if options.rayleigh_stiffness_beta.abs() <= 1e-18 {
            self.rayleigh_k0 = None;
            return Ok(());
        }
        let n_dofs = self.mesh.node_count() * 3;
        let d_mat = crate::elasticity::isotropic_elasticity_matrix(
            self.material.youngs_modulus_pa,
            self.material.poissons_ratio,
        )?;
        let mut k_rows: Vec<Vec<(usize, f64)>> = vec![Vec::with_capacity(48); n_dofs];
        let rotate_block = |r_rows: [[f64; 3]; 3], blk: [[f64; 3]; 3]| -> [[f64; 3]; 3] {
            let mut tmp = [[0.0_f64; 3]; 3];
            for i in 0..3 {
                for j in 0..3 {
                    tmp[i][j] =
                        r_rows[i][0] * blk[0][j] + r_rows[i][1] * blk[1][j] + r_rows[i][2] * blk[2][j];
                }
            }
            let mut out = [[0.0_f64; 3]; 3];
            for i in 0..3 {
                for j in 0..3 {
                    out[i][j] = tmp[i][0] * r_rows[j][0]
                        + tmp[i][1] * r_rows[j][1]
                        + tmp[i][2] * r_rows[j][2];
                }
            }
            out
        };
        let eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        match &self.elements {
            DynamicElements::Tet4(es) => {
                for (e_idx, e) in es.iter().enumerate() {
                    if !self.active_elements.get(e_idx).copied().unwrap_or(true) {
                        continue;
                    }
                    let ke = e.stiffness_matrix(&d_mat);
                    let r_rows = if options.corotated {
                        self.gp_rotations.get(e_idx).copied().unwrap_or(eye)
                    } else {
                        eye
                    };
                    for li in 0..4 {
                        let di = 3 * e.node_indices[li];
                        for lj in 0..4 {
                            let dj = 3 * e.node_indices[lj];
                            let mut blk = [[0.0_f64; 3]; 3];
                            for r in 0..3 {
                                for c in 0..3 {
                                    blk[r][c] = ke[(3 * li + r, 3 * lj + c)];
                                }
                            }
                            let rot_blk = if options.corotated {
                                rotate_block(r_rows, blk)
                            } else {
                                blk
                            };
                            for r in 0..3 {
                                for c in 0..3 {
                                    let v = rot_blk[r][c];
                                    if v.abs() > 1e-25 {
                                        k_rows[di + r].push((dj + c, v));
                                    }
                                }
                            }
                        }
                    }
                }
            }
            DynamicElements::Tet10(es) => {
                for (e_idx, e) in es.iter().enumerate() {
                    if !self.active_elements.get(e_idx).copied().unwrap_or(true) {
                        continue;
                    }
                    let ke = e.stiffness_matrix(&d_mat);
                    let r_rows = if options.corotated {
                        self.gp_rotations.get(4 * e_idx).copied().unwrap_or(eye)
                    } else {
                        eye
                    };
                    for li in 0..10 {
                        let di = 3 * e.node_indices[li];
                        for lj in 0..10 {
                            let dj = 3 * e.node_indices[lj];
                            let mut blk = [[0.0_f64; 3]; 3];
                            for r in 0..3 {
                                for c in 0..3 {
                                    blk[r][c] = ke[(3 * li + r, 3 * lj + c)];
                                }
                            }
                            let rot_blk = if options.corotated {
                                rotate_block(r_rows, blk)
                            } else {
                                blk
                            };
                            for r in 0..3 {
                                for c in 0..3 {
                                    let v = rot_blk[r][c];
                                    if v.abs() > 1e-25 {
                                        k_rows[di + r].push((dj + c, v));
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        self.rayleigh_k0 = Some(CsrMatrix::from_row_entries(n_dofs, n_dofs, k_rows));
        Ok(())
    }

    fn external_force_at(&self, time_s: f64) -> Vec<f64> {
        let n = self.mesh.node_count();
        let scale = self.force_curve.evaluate(time_s);
        let mut f = self.gravity_force.clone();
        for i in 0..n {
            if !self.active_nodes[i] {
                f[3 * i] = 0.0;
                f[3 * i + 1] = 0.0;
                f[3 * i + 2] = 0.0;
                continue;
            }
            let nf = self.boundary.nodal_forces.get(i).copied().unwrap_or([0.0; 3]);
            f[3 * i] += scale * nf[0];
            f[3 * i + 1] += scale * nf[1];
            f[3 * i + 2] += scale * nf[2];
        }
        f
    }

    fn effective_material(&self, enable_plasticity: bool) -> J2MaterialParams {
        if enable_plasticity {
            self.material
        } else {
            // Pure elastic response: raise yield strength to infinity while keeping E, nu exact.
            let mut m = self.material;
            m.yield_strength_pa = 1.0e30;
            m
        }
    }

    fn damping_force(&self, v: &[f64], opts: &HhtOptions) -> Vec<f64> {
        let n_dofs = v.len();
        let mut c_v = vec![0.0; n_dofs];
        if opts.rayleigh_mass_alpha.abs() > 1e-18 {
            let mut mv = vec![0.0; n_dofs];
            self.mass_matrix.spmv(v, &mut mv);
            for i in 0..n_dofs {
                c_v[i] += opts.rayleigh_mass_alpha * mv[i];
            }
        }
        if opts.rayleigh_stiffness_beta.abs() > 1e-18 {
            if let Some(ref k0) = self.rayleigh_k0 {
                let mut kv = vec![0.0; n_dofs];
                k0.spmv(v, &mut kv);
                for i in 0..n_dofs {
                    c_v[i] += opts.rayleigh_stiffness_beta * kv[i];
                }
            }
        }
        c_v
    }

    fn kinetic_energy(&self) -> f64 {
        let mut mv = vec![0.0; self.v.len()];
        self.mass_matrix.spmv(&self.v, &mut mv);
        0.5 * dot_slice(&self.v, &mv)
    }

    fn fill_stiffness_scales_into(&self, scales: &mut Vec<f64>) {
        let n_elem = self.elements.element_count();
        scales.resize(n_elem, 1.0);
        if let Some(dp) = self.damage_params {
            match self.fracture_topology_mode {
                FractureTopologyMode::ElementErosion => {
                    for (e, ds) in self.damage_states.iter().enumerate() {
                        if !self.active_elements[e] || ds.eroded {
                            scales[e] = 0.0;
                        } else {
                            scales[e] =
                                effective_stiffness_factor(ds.damage, dp.min_residual_stiffness);
                        }
                    }
                }
                FractureTopologyMode::FaceSplitting => {
                    let computed = compute_face_splitting_stiffness_scales(
                        &self.mesh,
                        &self.active_elements,
                        &self.damage_states,
                        &self.crack_pairs,
                        self.body_idx,
                        dp.min_residual_stiffness,
                    );
                    for (e, &act) in self.active_elements.iter().enumerate() {
                        scales[e] = if act { computed[e] } else { 0.0 };
                    }
                }
            }
        } else {
            for (e, &act) in self.active_elements.iter().enumerate() {
                scales[e] = if act { 1.0 } else { 0.0 };
            }
        }
    }

    fn stiffness_scales(&self) -> Vec<f64> {
        let mut scales = Vec::new();
        self.fill_stiffness_scales_into(&mut scales);
        scales
    }

    fn deformed_positions_slice(&self) -> Vec<[f64; 3]> {
        self.mesh
            .nodes
            .iter()
            .enumerate()
            .map(|(i, node)| {
                let p = node.position;
                [
                    p[0] + self.u[3 * i],
                    p[1] + self.u[3 * i + 1],
                    p[2] + self.u[3 * i + 2],
                ]
            })
            .collect()
    }

    fn nodal_velocities_slice(&self) -> Vec<[f64; 3]> {
        (0..self.mesh.node_count())
            .map(|i| [self.v[3 * i], self.v[3 * i + 1], self.v[3 * i + 2]])
            .collect()
    }

    fn build_frame_snapshot(&self) -> DynamicBodyFrame {
        let n = self.mesh.node_count();
        let mut deformed_positions = Vec::with_capacity(n);
        let mut displacements = Vec::with_capacity(n);
        let mut velocities = Vec::with_capacity(n);
        let mut max_disp = 0.0_f64;

        for i in 0..n {
            let p = self.mesh.nodes[i].position;
            let u = [self.u[3 * i], self.u[3 * i + 1], self.u[3 * i + 2]];
            let v = [self.v[3 * i], self.v[3 * i + 1], self.v[3 * i + 2]];
            if self.active_nodes[i] {
                let mag = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
                max_disp = max_disp.max(mag);
            }
            deformed_positions.push([p[0] + u[0], p[1] + u[1], p[2] + u[2]]);
            displacements.push(u);
            velocities.push(v);
        }

        // Volume-weighted nodal averaging of von Mises stress, equivalent plastic strain, and damage
        let mut vm_num = vec![0.0; n];
        let mut ep_num = vec![0.0; n];
        let mut dmg_num = vec![0.0; n];
        let mut vol_den = vec![0.0; n];

        let mut max_vm = 0.0_f64;
        let mut max_ep = 0.0_f64;
        let mut max_dmg = 0.0_f64;
        let mut active_elem_count = 0usize;

        match &self.elements {
            DynamicElements::Tet4(elems) => {
                for (e_idx, elem) in elems.iter().enumerate() {
                    let dmg = self
                        .damage_states
                        .get(e_idx)
                        .map(|d| d.damage)
                        .unwrap_or(0.0);
                    max_dmg = max_dmg.max(dmg);
                    if !self.active_elements[e_idx] {
                        continue;
                    }
                    active_elem_count += 1;
                    let gp = &self.gp_states[e_idx];
                    let stress_v = Vector6::from(gp.stress);
                    let vm = von_mises_from_voigt(&stress_v) * (1.0 - dmg).max(0.0);
                    let ep = gp.equivalent_plastic_strain;
                    max_vm = max_vm.max(vm);
                    max_ep = max_ep.max(ep);
                    let w = elem.volume;
                    for &nid in &elem.node_indices {
                        vm_num[nid] += vm * w;
                        ep_num[nid] += ep * w;
                        dmg_num[nid] += dmg * w;
                        vol_den[nid] += w;
                    }
                }
            }
            DynamicElements::Tet10(elems) => {
                for (e_idx, elem) in elems.iter().enumerate() {
                    let dmg = self
                        .damage_states
                        .get(e_idx)
                        .map(|d| d.damage)
                        .unwrap_or(0.0);
                    max_dmg = max_dmg.max(dmg);
                    if !self.active_elements[e_idx] {
                        continue;
                    }
                    active_elem_count += 1;
                    let base = e_idx * 4;
                    let mut vm_e = 0.0;
                    let mut ep_e = 0.0;
                    for q in 0..4 {
                        let gp = &self.gp_states[base + q];
                        let stress_v = Vector6::from(gp.stress);
                        let vm_q = von_mises_from_voigt(&stress_v) * (1.0 - dmg).max(0.0);
                        vm_e += 0.25 * vm_q;
                        ep_e += 0.25 * gp.equivalent_plastic_strain;
                        max_vm = max_vm.max(vm_q);
                        max_ep = max_ep.max(gp.equivalent_plastic_strain);
                    }
                    let w = self.element_volumes[e_idx];
                    for &nid in &elem.node_indices {
                        vm_num[nid] += vm_e * w;
                        ep_num[nid] += ep_e * w;
                        dmg_num[nid] += dmg * w;
                        vol_den[nid] += w;
                    }
                }
            }
        }

        let mut nodal_von_mises_pa = vec![0.0; n];
        let mut nodal_equiv_plastic_strain = vec![0.0; n];
        let mut nodal_damage = vec![0.0; n];
        for i in 0..n {
            if vol_den[i] > 1e-24 {
                nodal_von_mises_pa[i] = vm_num[i] / vol_den[i];
                nodal_equiv_plastic_strain[i] = ep_num[i] / vol_den[i];
                nodal_damage[i] = dmg_num[i] / vol_den[i];
            }
        }

        DynamicBodyFrame {
            part_id: self.part_id.clone(),
            node_count: n,
            deformed_positions,
            displacements,
            velocities,
            nodal_von_mises_pa,
            nodal_equiv_plastic_strain,
            nodal_damage,
            eroded_element_indices: self.eroded_elements.clone(),
            active_element_count: active_elem_count,
            max_displacement_m: max_disp,
            max_von_mises_pa: max_vm,
            max_equiv_plastic_strain: max_ep,
            max_damage: max_dmg,
            split_face_count: self.split_faces.len(),
            max_crack_self_penetration_m: self.last_crack_self_penetration_m,
            crack_self_contact_force_n: self.last_crack_self_contact_force_n,
        }
    }
}

#[inline]
fn dot_slice(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b.iter()).map(|(&x, &y)| x * y).sum()
}

#[inline]
fn norm_slice(a: &[f64]) -> f64 {
    dot_slice(a, a).sqrt()
}

/// Windowed Anderson Acceleration (DIIS / Pulay mixing) with Modified Gram-Schmidt QR
/// and collinearity dropping. Eliminates low-rank tangent mismatches (such as omitted
/// geometric stiffness or slowly shifting plasticity zones) while keeping K_eff SPD
/// and reusing the cached LDL^T factorization from Newton iter 0.
struct AndersonAccelerator {
    window: usize,
    has_f_prev: bool,
    f_prev: Vec<f64>,
    df_hist: Vec<Vec<f64>>,
    dg_hist: Vec<Vec<f64>>,
    df_pool: Vec<Vec<f64>>,
    dg_pool: Vec<Vec<f64>>,
    q_cols: Vec<Vec<f64>>,
}

impl AndersonAccelerator {
    fn new(window: usize) -> Self {
        let w = window.max(1);
        Self {
            window: w,
            has_f_prev: false,
            f_prev: Vec::new(),
            df_hist: Vec::with_capacity(w),
            dg_hist: Vec::with_capacity(w),
            df_pool: Vec::with_capacity(w),
            dg_pool: Vec::with_capacity(w),
            q_cols: (0..w).map(|_| Vec::new()).collect(),
        }
    }

    fn reset(&mut self) {
        self.has_f_prev = false;
        self.df_pool.append(&mut self.df_hist);
        self.dg_pool.append(&mut self.dg_hist);
    }

    fn reset_with_seed(&mut self, f0: &[f64]) {
        self.f_prev.clear();
        self.f_prev.extend_from_slice(f0);
        self.has_f_prev = true;
        self.df_pool.append(&mut self.df_hist);
        self.dg_pool.append(&mut self.dg_hist);
    }

    #[inline]
    fn is_active(&self) -> bool {
        !self.df_hist.is_empty()
    }

    fn step(&mut self, du_prev: &[f64], f_curr: &[f64]) -> Vec<f64> {
        let n = f_curr.len();
        if n == 0 || du_prev.len() != n {
            self.reset_with_seed(f_curr);
            return f_curr.to_vec();
        }

        if self.has_f_prev && self.f_prev.len() == n {
            let mut df = self.df_pool.pop().unwrap_or_default();
            let mut dg = self.dg_pool.pop().unwrap_or_default();
            df.resize(n, 0.0);
            dg.resize(n, 0.0);
            let mut df_sq = 0.0_f64;
            for i in 0..n {
                let d = f_curr[i] - self.f_prev[i];
                df[i] = d;
                dg[i] = du_prev[i] + d;
                df_sq += d * d;
            }
            let f_norm = norm_slice(f_curr);
            if df_sq.is_finite() && df_sq.sqrt() > 1e-14 * f_norm.max(1e-12) {
                if self.df_hist.len() == self.window {
                    let old_df = self.df_hist.remove(0);
                    let old_dg = self.dg_hist.remove(0);
                    self.df_pool.push(old_df);
                    self.dg_pool.push(old_dg);
                }
                self.df_hist.push(df);
                self.dg_hist.push(dg);
            } else {
                self.df_pool.push(df);
                self.dg_pool.push(dg);
            }
        }
        self.f_prev.clear();
        self.f_prev.extend_from_slice(f_curr);
        self.has_f_prev = true;

        let m = self.df_hist.len();
        if m == 0 {
            return f_curr.to_vec();
        }

        // Modified Gram-Schmidt QR on columns df_hist[0..m] using reusable q_cols buffers
        let mut r_mat = [[0.0_f64; 8]; 8];
        let mut active = [false; 8];
        let m_cap = m.min(8);

        for j in 0..m_cap {
            let col_norm = norm_slice(&self.df_hist[j]);
            let (prev_qs, cur_slice) = self.q_cols.split_at_mut(j);
            let v = &mut cur_slice[0];
            v.clear();
            v.extend_from_slice(&self.df_hist[j]);
            for i in 0..j {
                if !active[i] {
                    continue;
                }
                let qi = &prev_qs[i];
                let rij = dot_slice(qi, v);
                r_mat[i][j] = rij;
                for (vk, &qik) in v.iter_mut().zip(qi.iter()) {
                    *vk -= rij * qik;
                }
            }
            let rjj = norm_slice(v);
            if !rjj.is_finite() || rjj <= 1e-10 * col_norm.max(1e-30) {
                active[j] = false;
            } else {
                active[j] = true;
                r_mat[j][j] = rjj;
                let inv = 1.0 / rjj;
                for val in v.iter_mut() {
                    *val *= inv;
                }
            }
        }

        let mut rhs = [0.0_f64; 8];
        for i in 0..m_cap {
            if active[i] {
                rhs[i] = dot_slice(&self.q_cols[i], f_curr);
            }
        }

        let mut gamma = [0.0_f64; 8];
        for i in (0..m_cap).rev() {
            if !active[i] {
                continue;
            }
            let mut s = rhs[i];
            for j in (i + 1)..m_cap {
                if active[j] {
                    s -= r_mat[i][j] * gamma[j];
                }
            }
            gamma[i] = s / r_mat[i][i];
        }

        let mut dy = f_curr.to_vec();
        for (&g, dg) in gamma.iter().zip(self.dg_hist.iter()).take(m_cap) {
            if g != 0.0 && g.is_finite() {
                for (dk, &dgk) in dy.iter_mut().zip(dg.iter()) {
                    *dk -= g * dgk;
                }
            }
        }

        let f_norm = norm_slice(f_curr);
        let dy_norm = norm_slice(&dy);
        if !dy_norm.is_finite() || dy_norm > 8.0 * f_norm.max(1e-30) {
            self.reset_with_seed(f_curr);
            return f_curr.to_vec();
        }
        dy
    }
}

#[inline]
fn matrix3_to_rows(m: &Matrix3<f64>) -> [[f64; 3]; 3] {
    [
        [m[(0, 0)], m[(0, 1)], m[(0, 2)]],
        [m[(1, 0)], m[(1, 1)], m[(1, 2)]],
        [m[(2, 0)], m[(2, 1)], m[(2, 2)]],
    ]
}

/// Reusable scratch workspace for zero-allocation single-body continuum force evaluation.
struct SingleBodyForceWorkspace {
    scratch_f: Vec<Vec<f64>>,
    f_int: Vec<f64>,
    gp_states: Vec<GaussPointState>,
    gp_rotations: Vec<[[f64; 3]; 3]>,
    scales: Vec<f64>,
}

impl SingleBodyForceWorkspace {
    fn new() -> Self {
        Self {
            scratch_f: Vec::new(),
            f_int: Vec::new(),
            gp_states: Vec::new(),
            gp_rotations: Vec::new(),
            scales: Vec::new(),
        }
    }

    fn recycle(
        &mut self,
        f_int: Vec<f64>,
        gp_states: Vec<GaussPointState>,
        gp_rotations: Vec<[[f64; 3]; 3]>,
    ) {
        if f_int.capacity() >= self.f_int.capacity() {
            self.f_int = f_int;
        }
        if gp_states.capacity() >= self.gp_states.capacity() {
            self.gp_states = gp_states;
        }
        if gp_rotations.capacity() >= self.gp_rotations.capacity() {
            self.gp_rotations = gp_rotations;
        }
    }
}

/// Evaluates element internal forces without allocating/computing element tangent matrices.
#[allow(clippy::type_complexity)]
fn evaluate_body_continuum_forces(
    body: &BodyRuntime,
    u_trial: &[f64],
    opts: &HhtOptions,
) -> (Vec<f64>, Vec<GaussPointState>, Vec<[[f64; 3]; 3]>, f64, f64) {
    let mut ws = SingleBodyForceWorkspace::new();
    evaluate_body_continuum_forces_ws(body, u_trial, opts, &mut ws)
}

/// Evaluates element internal forces reusing persistent scratch buffers in `ws`.
#[allow(clippy::type_complexity)]
fn evaluate_body_continuum_forces_ws(
    body: &BodyRuntime,
    u_trial: &[f64],
    opts: &HhtOptions,
    ws: &mut SingleBodyForceWorkspace,
) -> (Vec<f64>, Vec<GaussPointState>, Vec<[[f64; 3]; 3]>, f64, f64) {
    let n_dofs = body.mesh.node_count() * 3;
    let mut f_int = std::mem::take(&mut ws.f_int);
    f_int.resize(n_dofs, 0.0);
    f_int.fill(0.0);

    let mat = body.effective_material(opts.enable_plasticity);
    body.fill_stiffness_scales_into(&mut ws.scales);
    let scales = ws.scales.as_slice();
    let prev_gp = &body.gp_states;
    let active = &body.active_elements;
    let mut total_we = 0.0_f64;
    let mut total_wp = 0.0_f64;

    let eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let n_workers = rayon::current_num_threads().max(1);

    match &body.elements {
        DynamicElements::Tet4(elems) => {
            let n_elems = elems.len();
            let mut new_gp = std::mem::take(&mut ws.gp_states);
            new_gp.resize(n_elems, GaussPointState::default());
            let mut new_rots = std::mem::take(&mut ws.gp_rotations);
            new_rots.resize(n_elems, eye);

            if n_elems >= DYNAMICS_PAR_THRESHOLD {
                let chunk_sz = n_elems.div_ceil(n_workers).max(1);
                let n_chunks = n_elems.div_ceil(chunk_sz).max(1);
                if ws.scratch_f.len() != n_chunks {
                    ws.scratch_f = (0..n_chunks).map(|_| vec![0.0_f64; n_dofs]).collect();
                } else {
                    for sf in &mut ws.scratch_f {
                        if sf.len() != n_dofs {
                            sf.resize(n_dofs, 0.0);
                        }
                    }
                }
                let energies: Vec<(f64, f64)> = ws
                    .scratch_f
                    .par_iter_mut()
                    .zip(elems.par_chunks(chunk_sz))
                    .zip(scales.par_chunks(chunk_sz))
                    .zip(active.par_chunks(chunk_sz))
                    .zip(prev_gp.par_chunks(chunk_sz))
                    .zip(new_gp.par_chunks_mut(chunk_sz))
                    .zip(new_rots.par_chunks_mut(chunk_sz))
                    .map(|((((((local_f, ec), stc), ac), pgc), ngc), nrc)| {
                        local_f.fill(0.0);
                        let mut we = 0.0_f64;
                        let mut wp = 0.0_f64;
                        for (idx, elem) in ec.iter().enumerate() {
                            if !ac[idx] {
                                ngc[idx] = pgc[idx];
                                nrc[idx] = eye;
                                continue;
                            }
                            let d_scale = stc[idx];
                            let mut u_elem = Vector12::zeros();
                            let mut elem_dofs = [0usize; 12];
                            for (li, &nid) in elem.node_indices.iter().enumerate() {
                                let d0 = 3 * nid;
                                elem_dofs[3 * li] = d0;
                                elem_dofs[3 * li + 1] = d0 + 1;
                                elem_dofs[3 * li + 2] = d0 + 2;
                                u_elem[3 * li] = u_trial[d0];
                                u_elem[3 * li + 1] = u_trial[d0 + 1];
                                u_elem[3 * li + 2] = u_trial[d0 + 2];
                            }
                            let (f_e, rm, r_mat) = elem.evaluate_nonlinear_forces_only(
                                &u_elem,
                                &pgc[idx],
                                &mat,
                                opts.corotated,
                            );
                            ngc[idx] = rm.state;
                            nrc[idx] = matrix3_to_rows(&r_mat);
                            we += d_scale * rm.elastic_energy_density * elem.volume;
                            wp += rm.state.plastic_energy_density * elem.volume;
                            for a in 0..12 {
                                local_f[elem_dofs[a]] += d_scale * f_e[a];
                            }
                        }
                        (we, wp)
                    })
                    .collect();
                if n_dofs >= 8192 {
                    let f_slices: Vec<&[f64]> = ws.scratch_f.iter().map(Vec::as_slice).collect();
                    f_int
                        .par_chunks_mut(2048)
                        .enumerate()
                        .for_each(|(c_idx, out_c)| {
                            let start = c_idx * 2048;
                            for (ci, fs) in f_slices.iter().enumerate() {
                                let src = &fs[start..start + out_c.len()];
                                if ci == 0 {
                                    out_c.copy_from_slice(src);
                                } else {
                                    for (o, &v) in out_c.iter_mut().zip(src.iter()) {
                                        *o += v;
                                    }
                                }
                            }
                        });
                } else {
                    for lf in ws.scratch_f.iter() {
                        for (fo, &v) in f_int.iter_mut().zip(lf.iter()) {
                            *fo += v;
                        }
                    }
                }
                for &(we, wp) in &energies {
                    total_we += we;
                    total_wp += wp;
                }
            } else {
                for (e_idx, elem) in elems.iter().enumerate() {
                    if !active[e_idx] {
                        new_gp[e_idx] = prev_gp[e_idx];
                        new_rots[e_idx] = eye;
                        continue;
                    }
                    let d_scale = scales[e_idx];
                    let mut u_elem = Vector12::zeros();
                    let mut elem_dofs = [0usize; 12];
                    for (li, &nid) in elem.node_indices.iter().enumerate() {
                        let d0 = 3 * nid;
                        elem_dofs[3 * li] = d0;
                        elem_dofs[3 * li + 1] = d0 + 1;
                        elem_dofs[3 * li + 2] = d0 + 2;
                        u_elem[3 * li] = u_trial[d0];
                        u_elem[3 * li + 1] = u_trial[d0 + 1];
                        u_elem[3 * li + 2] = u_trial[d0 + 2];
                    }
                    let (f_e, rm, r_mat) = elem.evaluate_nonlinear_forces_only(
                        &u_elem,
                        &prev_gp[e_idx],
                        &mat,
                        opts.corotated,
                    );
                    new_gp[e_idx] = rm.state;
                    new_rots[e_idx] = matrix3_to_rows(&r_mat);
                    total_we += d_scale * rm.elastic_energy_density * elem.volume;
                    total_wp += rm.state.plastic_energy_density * elem.volume;
                    for a in 0..12 {
                        f_int[elem_dofs[a]] += d_scale * f_e[a];
                    }
                }
            }
            (f_int, new_gp, new_rots, total_we, total_wp)
        }
        DynamicElements::Tet10(elems) => {
            let n_elems = elems.len();
            let mut new_gp = std::mem::take(&mut ws.gp_states);
            new_gp.resize(n_elems * 4, GaussPointState::default());
            let mut new_rots = std::mem::take(&mut ws.gp_rotations);
            new_rots.resize(n_elems * 4, eye);

            if n_elems >= DYNAMICS_PAR_THRESHOLD {
                let chunk_sz = n_elems.div_ceil(n_workers).max(1);
                let n_chunks = n_elems.div_ceil(chunk_sz).max(1);
                if ws.scratch_f.len() != n_chunks {
                    ws.scratch_f = (0..n_chunks).map(|_| vec![0.0_f64; n_dofs]).collect();
                } else {
                    for sf in &mut ws.scratch_f {
                        if sf.len() != n_dofs {
                            sf.resize(n_dofs, 0.0);
                        }
                    }
                }
                let energies: Vec<(f64, f64)> = ws
                    .scratch_f
                    .par_iter_mut()
                    .zip(elems.par_chunks(chunk_sz))
                    .zip(scales.par_chunks(chunk_sz))
                    .zip(active.par_chunks(chunk_sz))
                    .zip(prev_gp.par_chunks(chunk_sz * 4))
                    .zip(new_gp.par_chunks_mut(chunk_sz * 4))
                    .zip(new_rots.par_chunks_mut(chunk_sz * 4))
                    .map(|((((((local_f, ec), stc), ac), pgc), ngc), nrc)| {
                        local_f.fill(0.0);
                        let mut we = 0.0_f64;
                        let mut wp = 0.0_f64;
                        for (idx, elem) in ec.iter().enumerate() {
                            let base = idx * 4;
                            if !ac[idx] {
                                for q in 0..4 {
                                    ngc[base + q] = pgc[base + q];
                                    nrc[base + q] = eye;
                                }
                                continue;
                            }
                            let d_scale = stc[idx];
                            let mut u_elem = Vector30::zeros();
                            let mut elem_dofs = [0usize; 30];
                            for (li, &nid) in elem.node_indices.iter().enumerate() {
                                let d0 = 3 * nid;
                                elem_dofs[3 * li] = d0;
                                elem_dofs[3 * li + 1] = d0 + 1;
                                elem_dofs[3 * li + 2] = d0 + 2;
                                u_elem[3 * li] = u_trial[d0];
                                u_elem[3 * li + 1] = u_trial[d0 + 1];
                                u_elem[3 * li + 2] = u_trial[d0 + 2];
                            }
                            let prev4 =
                                [pgc[base], pgc[base + 1], pgc[base + 2], pgc[base + 3]];
                            let (f_e, rms, rots) = elem.evaluate_nonlinear_forces_only(
                                &u_elem,
                                &prev4,
                                &mat,
                                opts.corotated,
                            );
                            for q in 0..4 {
                                ngc[base + q] = rms[q].state;
                                nrc[base + q] = matrix3_to_rows(&rots[q]);
                            }
                            for (rm, &gw) in rms.iter().zip(elem.gauss_weights.iter()) {
                                we += d_scale * rm.elastic_energy_density * gw;
                                wp += rm.state.plastic_energy_density * gw;
                            }
                            for a in 0..30 {
                                local_f[elem_dofs[a]] += d_scale * f_e[a];
                            }
                        }
                        (we, wp)
                    })
                    .collect();
                if n_dofs >= 8192 {
                    let f_slices: Vec<&[f64]> = ws.scratch_f.iter().map(Vec::as_slice).collect();
                    f_int
                        .par_chunks_mut(2048)
                        .enumerate()
                        .for_each(|(c_idx, out_c)| {
                            let start = c_idx * 2048;
                            for (ci, fs) in f_slices.iter().enumerate() {
                                let src = &fs[start..start + out_c.len()];
                                if ci == 0 {
                                    out_c.copy_from_slice(src);
                                } else {
                                    for (o, &v) in out_c.iter_mut().zip(src.iter()) {
                                        *o += v;
                                    }
                                }
                            }
                        });
                } else {
                    for lf in ws.scratch_f.iter() {
                        for (fo, &v) in f_int.iter_mut().zip(lf.iter()) {
                            *fo += v;
                        }
                    }
                }
                for &(we, wp) in &energies {
                    total_we += we;
                    total_wp += wp;
                }
            } else {
                for (e_idx, elem) in elems.iter().enumerate() {
                    let base = e_idx * 4;
                    if !active[e_idx] {
                        for q in 0..4 {
                            new_gp[base + q] = prev_gp[base + q];
                            new_rots[base + q] = eye;
                        }
                        continue;
                    }
                    let d_scale = scales[e_idx];
                    let mut u_elem = Vector30::zeros();
                    let mut elem_dofs = [0usize; 30];
                    for (li, &nid) in elem.node_indices.iter().enumerate() {
                        let d0 = 3 * nid;
                        elem_dofs[3 * li] = d0;
                        elem_dofs[3 * li + 1] = d0 + 1;
                        elem_dofs[3 * li + 2] = d0 + 2;
                        u_elem[3 * li] = u_trial[d0];
                        u_elem[3 * li + 1] = u_trial[d0 + 1];
                        u_elem[3 * li + 2] = u_trial[d0 + 2];
                    }
                    let prev4 = [
                        prev_gp[base],
                        prev_gp[base + 1],
                        prev_gp[base + 2],
                        prev_gp[base + 3],
                    ];
                    let (f_e, rms, rots) = elem.evaluate_nonlinear_forces_only(
                        &u_elem,
                        &prev4,
                        &mat,
                        opts.corotated,
                    );
                    for q in 0..4 {
                        new_gp[base + q] = rms[q].state;
                        new_rots[base + q] = matrix3_to_rows(&rots[q]);
                    }
                    for (rm, &gw) in rms.iter().zip(elem.gauss_weights.iter()) {
                        total_we += d_scale * rm.elastic_energy_density * gw;
                        total_wp += rm.state.plastic_energy_density * gw;
                    }
                    for a in 0..30 {
                        f_int[elem_dofs[a]] += d_scale * f_e[a];
                    }
                }
            }
            (f_int, new_gp, new_rots, total_we, total_wp)
        }
    }
}

#[derive(Debug, Clone, Default)]
struct ResidualWorkspace {
    r_red: Vec<f64>,
    m_a: Vec<f64>,
    c_v: Vec<f64>,
    damp_tmp: Vec<f64>,
    mod_cand: Vec<f64>,
}

#[derive(Clone, Copy)]
struct TrialKinematicsRef<'a> {
    u: &'a [Vec<f64>],
    v: &'a [Vec<f64>],
    a: &'a [Vec<f64>],
    q: &'a [f64],
    q_dot: &'a [f64],
    q_ddot: &'a [f64],
}

#[derive(Debug, Clone, Default)]
struct SavedLsState {
    valid: bool,
    u: Vec<Vec<f64>>,
    v: Vec<Vec<f64>>,
    a: Vec<Vec<f64>>,
    q: Vec<f64>,
    q_dot: Vec<f64>,
    q_ddot: Vec<f64>,
    dy_red: Vec<f64>,
}

impl SavedLsState {
    fn copy_from_trials(&mut self, state: TrialKinematicsRef<'_>) {
        if self.u.len() != state.u.len() {
            self.u = state.u.to_vec();
            self.v = state.v.to_vec();
            self.a = state.a.to_vec();
        } else {
            for b in 0..state.u.len() {
                self.u[b].resize(state.u[b].len(), 0.0);
                self.u[b].copy_from_slice(&state.u[b]);
                self.v[b].resize(state.v[b].len(), 0.0);
                self.v[b].copy_from_slice(&state.v[b]);
                self.a[b].resize(state.a[b].len(), 0.0);
                self.a[b].copy_from_slice(&state.a[b]);
            }
        }
        self.q.resize(state.q.len(), 0.0);
        self.q.copy_from_slice(state.q);
        self.q_dot.resize(state.q_dot.len(), 0.0);
        self.q_dot.copy_from_slice(state.q_dot);
        self.q_ddot.resize(state.q_ddot.len(), 0.0);
        self.q_ddot.copy_from_slice(state.q_ddot);
    }

    fn copy_trials_from(&mut self, other: &Self) {
        self.copy_from_trials(TrialKinematicsRef {
            u: &other.u,
            v: &other.v,
            a: &other.a,
            q: &other.q,
            q_dot: &other.q_dot,
            q_ddot: &other.q_ddot,
        });
    }

    fn save_with_dy(&mut self, state: TrialKinematicsRef<'_>, dy_red: &[f64]) {
        self.copy_from_trials(state);
        self.dy_red.resize(dy_red.len(), 0.0);
        self.dy_red.copy_from_slice(dy_red);
        self.valid = true;
    }
}

#[allow(clippy::too_many_arguments)]
fn compute_hht_residual_into(
    bodies: &[BodyRuntime],
    dof_sys: &DynamicDofSystem,
    v_state: &[Vec<f64>],
    a_state: &[Vec<f64>],
    f_res_bodies: &[Vec<f64>],
    f_ext_next: &[Vec<f64>],
    c_v_prev: &[Vec<f64>],
    pilot_efforts: &[f64],
    alpha: f64,
    options: &HhtOptions,
    ws: &mut ResidualWorkspace,
) -> (f64, f64, f64) {
    let n_red = dof_sys.n_reduced;
    let n_free_nodal = dof_sys.n_free_nodal;
    ws.r_red.resize(n_red, 0.0);
    ws.r_red.fill(0.0);
    let mut scale_sq = 0.0_f64;

    let has_rayleigh = options.rayleigh_mass_alpha.abs() > 1e-18
        || options.rayleigh_stiffness_beta.abs() > 1e-18;

    for (b, body) in bodies.iter().enumerate() {
        let nd = body.u.len();
        ws.m_a.resize(nd, 0.0);
        body.mass_matrix.spmv(&a_state[b], &mut ws.m_a);

        if has_rayleigh {
            ws.c_v.resize(nd, 0.0);
            ws.c_v.fill(0.0);
            if options.rayleigh_mass_alpha.abs() > 1e-18 {
                ws.damp_tmp.resize(nd, 0.0);
                body.mass_matrix.spmv(&v_state[b], &mut ws.damp_tmp);
                for (cv, &mv) in ws.c_v.iter_mut().zip(ws.damp_tmp.iter()) {
                    *cv += options.rayleigh_mass_alpha * mv;
                }
            }
            if options.rayleigh_stiffness_beta.abs() > 1e-18 {
                if let Some(ref k0) = body.rayleigh_k0 {
                    ws.damp_tmp.resize(nd, 0.0);
                    k0.spmv(&v_state[b], &mut ws.damp_tmp);
                    for (cv, &kv) in ws.c_v.iter_mut().zip(ws.damp_tmp.iter()) {
                        *cv += options.rayleigh_stiffness_beta * kv;
                    }
                }
            }
        }

        let r_red = &mut ws.r_red;
        let m_a = &ws.m_a;
        let c_v_next = &ws.c_v;
        let d_map = &dof_sys.dof_maps[b];
        let f_ext_n = &f_ext_next[b];
        let f_ext_p = &body.f_ext_prev;
        let f_int_n = &f_res_bodies[b];
        let f_int_p = &body.f_int_prev;
        let cv_p = &c_v_prev[b];
        let one_plus_alpha = 1.0 + alpha;

        if has_rayleigh {
            for d in 0..nd {
                if let Some((ri, w)) = d_map[d].reduced_and_weight() {
                    let f_ext_hht = one_plus_alpha * f_ext_n[d] - alpha * f_ext_p[d];
                    let f_int_hht = one_plus_alpha * f_int_n[d] - alpha * f_int_p[d];
                    let f_damp_hht = one_plus_alpha * c_v_next[d] - alpha * cv_p[d];
                    r_red[ri] += w * (f_ext_hht - m_a[d] - f_damp_hht - f_int_hht);

                    let term = w.abs()
                        * f_ext_hht
                            .abs()
                            .max(m_a[d].abs())
                            .max(f_int_hht.abs());
                    scale_sq += term * term;
                }
            }
        } else {
            for d in 0..nd {
                if let Some((ri, w)) = d_map[d].reduced_and_weight() {
                    let f_ext_hht = one_plus_alpha * f_ext_n[d] - alpha * f_ext_p[d];
                    let f_int_hht = one_plus_alpha * f_int_n[d] - alpha * f_int_p[d];
                    r_red[ri] += w * (f_ext_hht - m_a[d] - f_int_hht);

                    let term = w.abs()
                        * f_ext_hht
                            .abs()
                            .max(m_a[d].abs())
                            .max(f_int_hht.abs());
                    scale_sq += term * term;
                }
            }
        }
    }
    for (p_idx, &(b_idx, h_idx)) in dof_sys.pilot_to_body_hub.iter().enumerate() {
        let pi = n_free_nodal + p_idx;
        let q_prev = bodies[b_idx].hubs[h_idx].q_effort_prev;
        let q_hht = (1.0 + alpha) * pilot_efforts[p_idx] - alpha * q_prev;
        ws.r_red[pi] += q_hht;
        scale_sq += q_hht * q_hht;
    }

    let r_norm = norm_slice(&ws.r_red);
    let f_ref = scale_sq.sqrt().max(1e-12);
    let rel_res = r_norm / f_ref;
    (r_norm, f_ref, rel_res)
}

/// Evaluates element internal forces and optionally tangent stiffness for one body (parallelized via `rayon`).
#[allow(clippy::type_complexity)]
fn evaluate_body_continuum(
    body: &BodyRuntime,
    u_trial: &[f64],
    opts: &HhtOptions,
    assemble_tangent: bool,
    dof_map: &[DynDofMap],
    tangent_scale: f64,
    row_entries: &mut [Vec<(usize, f64)>],
) -> (Vec<f64>, Vec<GaussPointState>, Vec<[[f64; 3]; 3]>, f64, f64) {
    if !assemble_tangent {
        return evaluate_body_continuum_forces(body, u_trial, opts);
    }

    let n_dofs = body.mesh.node_count() * 3;
    let mut f_int = vec![0.0; n_dofs];
    let mat = body.effective_material(opts.enable_plasticity);
    let scales = body.stiffness_scales();
    let prev_gp = &body.gp_states;
    let active = &body.active_elements;
    let mut total_we = 0.0_f64;
    let mut total_wp = 0.0_f64;

    match &body.elements {
        DynamicElements::Tet4(elems) => {
            let eval_fn = |(e_idx, elem): (usize, &Tet4Element)| {
                if !active[e_idx] {
                    return (
                        false,
                        0.0_f64,
                        [0usize; 12],
                        Vector12::zeros(),
                        crate::element::Matrix12::zeros(),
                        prev_gp[e_idx],
                        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                        0.0_f64,
                        0.0_f64,
                    );
                }
                let d_scale = scales[e_idx];
                let mut u_elem = Vector12::zeros();
                let mut elem_dofs = [0usize; 12];
                for (li, &nid) in elem.node_indices.iter().enumerate() {
                    let d0 = 3 * nid;
                    elem_dofs[3 * li] = d0;
                    elem_dofs[3 * li + 1] = d0 + 1;
                    elem_dofs[3 * li + 2] = d0 + 2;
                    u_elem[3 * li] = u_trial[d0];
                    u_elem[3 * li + 1] = u_trial[d0 + 1];
                    u_elem[3 * li + 2] = u_trial[d0 + 2];
                }
                let (f_e, k_e, rm, r_mat) = elem.evaluate_nonlinear(
                    &u_elem,
                    &prev_gp[e_idx],
                    &mat,
                    opts.corotated,
                    opts.include_geometric_stiffness && d_scale >= 0.99,
                );
                (
                    true,
                    d_scale,
                    elem_dofs,
                    f_e,
                    k_e,
                    rm.state,
                    matrix3_to_rows(&r_mat),
                    d_scale * rm.elastic_energy_density * elem.volume,
                    rm.state.plastic_energy_density * elem.volume,
                )
            };

            let results: Vec<_> = if elems.len() >= DYNAMICS_PAR_THRESHOLD {
                elems.par_iter().enumerate().map(eval_fn).collect()
            } else {
                elems.iter().enumerate().map(eval_fn).collect()
            };

            let mut new_gp = Vec::with_capacity(elems.len());
            let mut new_rots = Vec::with_capacity(elems.len());
            for (is_act, d_scale, elem_dofs, f_e, k_e, gp, rot, we, wp) in results {
                new_gp.push(gp);
                new_rots.push(rot);
                if !is_act {
                    continue;
                }
                total_we += we;
                total_wp += wp;
                for a in 0..12 {
                    f_int[elem_dofs[a]] += d_scale * f_e[a];
                }
                let k_mult = tangent_scale * d_scale;
                for a in 0..12 {
                    if let Some((fa, wa)) = dof_map[elem_dofs[a]].reduced_and_weight() {
                        let row_vec = &mut row_entries[fa];
                        for b in 0..12 {
                            if let Some((fb, wb)) = dof_map[elem_dofs[b]].reduced_and_weight() {
                                let val = k_mult * wa * wb * k_e[(a, b)];
                                row_vec.push((fb, val));
                            }
                        }
                    }
                }
            }
            (f_int, new_gp, new_rots, total_we, total_wp)
        }
        DynamicElements::Tet10(elems) => {
            let eval_fn = |(e_idx, elem): (usize, &Tet10Element)| {
                let base = e_idx * 4;
                let eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
                if !active[e_idx] {
                    return (
                        false,
                        0.0_f64,
                        [0usize; 30],
                        Vector30::zeros(),
                        crate::element::Matrix30::zeros(),
                        [
                            prev_gp[base],
                            prev_gp[base + 1],
                            prev_gp[base + 2],
                            prev_gp[base + 3],
                        ],
                        [eye; 4],
                        0.0_f64,
                        0.0_f64,
                    );
                }
                let d_scale = scales[e_idx];
                let mut u_elem = Vector30::zeros();
                let mut elem_dofs = [0usize; 30];
                for (li, &nid) in elem.node_indices.iter().enumerate() {
                    let d0 = 3 * nid;
                    elem_dofs[3 * li] = d0;
                    elem_dofs[3 * li + 1] = d0 + 1;
                    elem_dofs[3 * li + 2] = d0 + 2;
                    u_elem[3 * li] = u_trial[d0];
                    u_elem[3 * li + 1] = u_trial[d0 + 1];
                    u_elem[3 * li + 2] = u_trial[d0 + 2];
                }
                let prev4 = [
                    prev_gp[base],
                    prev_gp[base + 1],
                    prev_gp[base + 2],
                    prev_gp[base + 3],
                ];
                let (f_e, k_e, rms, rots) = elem.evaluate_nonlinear(
                    &u_elem,
                    &prev4,
                    &mat,
                    opts.corotated,
                    opts.include_geometric_stiffness && d_scale >= 0.99,
                );
                let mut we = 0.0;
                let mut wp = 0.0;
                for (rm, &gw) in rms.iter().zip(elem.gauss_weights.iter()) {
                    we += d_scale * rm.elastic_energy_density * gw;
                    wp += rm.state.plastic_energy_density * gw;
                }
                (
                    true,
                    d_scale,
                    elem_dofs,
                    f_e,
                    k_e,
                    [rms[0].state, rms[1].state, rms[2].state, rms[3].state],
                    [
                        matrix3_to_rows(&rots[0]),
                        matrix3_to_rows(&rots[1]),
                        matrix3_to_rows(&rots[2]),
                        matrix3_to_rows(&rots[3]),
                    ],
                    we,
                    wp,
                )
            };

            let results: Vec<_> = if elems.len() >= DYNAMICS_PAR_THRESHOLD {
                elems.par_iter().enumerate().map(eval_fn).collect()
            } else {
                elems.iter().enumerate().map(eval_fn).collect()
            };

            let mut new_gp = Vec::with_capacity(elems.len() * 4);
            let mut new_rots = Vec::with_capacity(elems.len() * 4);
            for (is_act, d_scale, elem_dofs, f_e, k_e, gp4, rots4, we, wp) in results {
                for q in 0..4 {
                    new_gp.push(gp4[q]);
                    new_rots.push(rots4[q]);
                }
                if !is_act {
                    continue;
                }
                total_we += we;
                total_wp += wp;
                for a in 0..30 {
                    f_int[elem_dofs[a]] += d_scale * f_e[a];
                }
                let k_mult = tangent_scale * d_scale;
                for a in 0..30 {
                    if let Some((fa, wa)) = dof_map[elem_dofs[a]].reduced_and_weight() {
                        let row_vec = &mut row_entries[fa];
                        for b in 0..30 {
                            if let Some((fb, wb)) = dof_map[elem_dofs[b]].reduced_and_weight() {
                                let val = k_mult * wa * wb * k_e[(a, b)];
                                row_vec.push((fb, val));
                            }
                        }
                    }
                }
            }
            (f_int, new_gp, new_rots, total_we, total_wp)
        }
    }
}

struct CachedSingleBodyTangentCsr {
    n_red: usize,
    active_elements: Vec<bool>,
    row_ptr: Vec<usize>,
    col_indices: Vec<usize>,
    /// Flat per-element `(b, a)` column-major CSR scatter slots (`u32::MAX` for fixed/inactive).
    elem_slots: Vec<u32>,
    /// `(slot, wa * wb * m_val)` for mass matrix scatter.
    mass_slots: Vec<(u32, f64)>,
    /// `(slot, wa * wb * k0_val)` for Rayleigh stiffness scatter.
    rayleigh_slots: Vec<(u32, f64)>,
    /// Reusable per-worker scratch buffers to avoid repeated OS mmap/page-fault churn.
    scratch_vals: Vec<Vec<f64>>,
    scratch_f: Vec<Vec<f64>>,
    scales: Vec<f64>,
    reusable_k_eff: Option<CsrMatrix>,
}

impl CachedSingleBodyTangentCsr {
    #[inline]
    fn find_slot(row_ptr: &[usize], col_indices: &[usize], fa: usize, fb: usize) -> u32 {
        let start = row_ptr[fa];
        let end = row_ptr[fa + 1];
        match col_indices[start..end].binary_search(&fb) {
            Ok(pos) => (start + pos) as u32,
            Err(_) => u32::MAX,
        }
    }

    fn build(body: &BodyRuntime, dof_map: &[DynDofMap], k_eff: &CsrMatrix) -> Self {
        let n_red = k_eff.nrows;
        let row_ptr = k_eff.row_ptr.clone();
        let col_indices = k_eff.col_indices.clone();
        let active = &body.active_elements;

        let elem_slots: Vec<u32> = match &body.elements {
            DynamicElements::Tet4(elems) => elems
                .par_iter()
                .enumerate()
                .flat_map_iter(|(e_idx, elem)| {
                    let mut slots = [u32::MAX; 144];
                    if active[e_idx] {
                        let mut dofs = [0usize; 12];
                        for (li, &nid) in elem.node_indices.iter().enumerate() {
                            dofs[3 * li] = 3 * nid;
                            dofs[3 * li + 1] = 3 * nid + 1;
                            dofs[3 * li + 2] = 3 * nid + 2;
                        }
                        for b in 0..12 {
                            if let Some((fb, _)) = dof_map[dofs[b]].reduced_and_weight() {
                                for a in 0..12 {
                                    if let Some((fa, _)) = dof_map[dofs[a]].reduced_and_weight() {
                                        slots[b * 12 + a] =
                                            Self::find_slot(&row_ptr, &col_indices, fa, fb);
                                    }
                                }
                            }
                        }
                    }
                    slots.into_iter()
                })
                .collect(),
            DynamicElements::Tet10(elems) => elems
                .par_iter()
                .enumerate()
                .flat_map_iter(|(e_idx, elem)| {
                    let mut slots = vec![u32::MAX; 900];
                    if active[e_idx] {
                        let mut dofs = [0usize; 30];
                        for (li, &nid) in elem.node_indices.iter().enumerate() {
                            dofs[3 * li] = 3 * nid;
                            dofs[3 * li + 1] = 3 * nid + 1;
                            dofs[3 * li + 2] = 3 * nid + 2;
                        }
                        for b in 0..30 {
                            if let Some((fb, _)) = dof_map[dofs[b]].reduced_and_weight() {
                                for a in 0..30 {
                                    if let Some((fa, _)) = dof_map[dofs[a]].reduced_and_weight() {
                                        slots[b * 30 + a] =
                                            Self::find_slot(&row_ptr, &col_indices, fa, fb);
                                    }
                                }
                            }
                        }
                    }
                    slots.into_iter()
                })
                .collect(),
        };

        let collect_csr_slots = |csr: &CsrMatrix| -> Vec<(u32, f64)> {
            let mut out = Vec::with_capacity(csr.values.len());
            for r in 0..csr.nrows {
                if let Some((fa, wa)) = dof_map[r].reduced_and_weight() {
                    for idx in csr.row_ptr[r]..csr.row_ptr[r + 1] {
                        let c = csr.col_indices[idx];
                        if let Some((fb, wb)) = dof_map[c].reduced_and_weight() {
                            let s = Self::find_slot(&row_ptr, &col_indices, fa, fb);
                            if s != u32::MAX {
                                out.push((s, wa * wb * csr.values[idx]));
                            }
                        }
                    }
                }
            }
            out
        };

        let mass_slots = collect_csr_slots(&body.mass_matrix);
        let rayleigh_slots = body
            .rayleigh_k0
            .as_ref()
            .map(collect_csr_slots)
            .unwrap_or_default();

        Self {
            n_red,
            active_elements: active.clone(),
            row_ptr,
            col_indices,
            elem_slots,
            mass_slots,
            rayleigh_slots,
            scratch_vals: Vec::new(),
            scratch_f: Vec::new(),
            scales: Vec::new(),
            reusable_k_eff: None,
        }
    }

    #[allow(clippy::too_many_arguments, clippy::type_complexity)]
    fn assemble(
        &mut self,
        body: &BodyRuntime,
        u_trial: &[f64],
        opts: &HhtOptions,
        tangent_scale: f64,
        m_scale: f64,
        ck_scale: f64,
        collect_forces: bool,
    ) -> (
        Option<(Vec<f64>, Vec<GaussPointState>, Vec<[[f64; 3]; 3]>, f64, f64)>,
        CsrMatrix,
    ) {
        let n_dofs = body.mesh.node_count() * 3;
        let nnz = self.col_indices.len();
        let mat = body.effective_material(opts.enable_plasticity);
        body.fill_stiffness_scales_into(&mut self.scales);
        let prev_gp = &body.gp_states;
        let active = &body.active_elements;
        let eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let n_workers = rayon::current_num_threads().max(1);
        let n_elems = body.elements.element_count();
        let chunk_sz = n_elems.div_ceil(n_workers).max(1);
        let n_chunks = n_elems.div_ceil(chunk_sz).max(1);

        if self.scratch_vals.len() != n_chunks {
            self.scratch_vals = (0..n_chunks).map(|_| vec![0.0_f64; nnz]).collect();
        } else {
            for sv in &mut self.scratch_vals {
                if sv.len() != nnz {
                    sv.resize(nnz, 0.0);
                }
            }
        }
        if collect_forces {
            if self.scratch_f.len() != n_chunks {
                self.scratch_f = (0..n_chunks).map(|_| vec![0.0_f64; n_dofs]).collect();
            } else {
                for sf in &mut self.scratch_f {
                    if sf.len() != n_dofs {
                        sf.resize(n_dofs, 0.0);
                    }
                }
            }
        }

        let mut k_eff = match self.reusable_k_eff.take() {
            Some(mut k) if k.nrows == self.n_red && k.values.len() == nnz => {
                k.values.fill(0.0);
                k
            }
            _ => CsrMatrix {
                nrows: self.n_red,
                ncols: self.n_red,
                row_ptr: self.row_ptr.clone(),
                col_indices: self.col_indices.clone(),
                values: vec![0.0_f64; nnz],
            },
        };

        let scales = &self.scales;
        let elem_slots = &self.elem_slots;
        let scratch_vals = &mut self.scratch_vals;
        let scratch_f = &mut self.scratch_f;
        let values = &mut k_eff.values;

        let (f_out, new_gp, new_rots, total_we, total_wp) = match &body.elements {
            DynamicElements::Tet4(elems) => {
                let mut new_gp = if collect_forces {
                    vec![GaussPointState::default(); n_elems]
                } else {
                    Vec::new()
                };
                let mut new_rots = if collect_forces {
                    vec![eye; n_elems]
                } else {
                    Vec::new()
                };

                let (total_we, total_wp) = if collect_forces {
                    let energies: Vec<(f64, f64)> = scratch_vals
                        .par_iter_mut()
                        .zip(scratch_f.par_iter_mut())
                        .zip(new_gp.par_chunks_mut(chunk_sz))
                        .zip(new_rots.par_chunks_mut(chunk_sz))
                        .enumerate()
                        .map(|(c_idx, (((local_vals, local_f), ngc), nrc))| {
                            local_vals.fill(0.0);
                            local_f.fill(0.0);
                            let start = c_idx * chunk_sz;
                            let end = (start + chunk_sz).min(n_elems);
                            let mut we = 0.0_f64;
                            let mut wp = 0.0_f64;
                            for (idx, e_idx) in (start..end).enumerate() {
                                if !active[e_idx] {
                                    ngc[idx] = prev_gp[e_idx];
                                    nrc[idx] = eye;
                                    continue;
                                }
                                let elem = &elems[e_idx];
                                let d_scale = scales[e_idx];
                                let mut u_elem = Vector12::zeros();
                                let mut elem_dofs = [0usize; 12];
                                for (li, &nid) in elem.node_indices.iter().enumerate() {
                                    let d0 = 3 * nid;
                                    elem_dofs[3 * li] = d0;
                                    elem_dofs[3 * li + 1] = d0 + 1;
                                    elem_dofs[3 * li + 2] = d0 + 2;
                                    u_elem[3 * li] = u_trial[d0];
                                    u_elem[3 * li + 1] = u_trial[d0 + 1];
                                    u_elem[3 * li + 2] = u_trial[d0 + 2];
                                }
                                let (f_e, k_e, rm, r_mat) = elem.evaluate_nonlinear(
                                    &u_elem,
                                    &prev_gp[e_idx],
                                    &mat,
                                    opts.corotated,
                                    opts.include_geometric_stiffness && d_scale >= 0.99,
                                );
                                ngc[idx] = rm.state;
                                nrc[idx] = matrix3_to_rows(&r_mat);
                                we += d_scale * rm.elastic_energy_density * elem.volume;
                                wp += rm.state.plastic_energy_density * elem.volume;
                                for a in 0..12 {
                                    local_f[elem_dofs[a]] += d_scale * f_e[a];
                                }
                                let k_mult = tangent_scale * d_scale;
                                let slots_e = &elem_slots[e_idx * 144..(e_idx + 1) * 144];
                                for (&vk, &s_u32) in k_e.as_slice().iter().zip(slots_e.iter()) {
                                    let s = s_u32 as usize;
                                    if s < nnz {
                                        local_vals[s] += k_mult * vk;
                                    }
                                }
                            }
                            (we, wp)
                        })
                        .collect();
                    let twe = energies.iter().map(|p| p.0).sum();
                    let twp = energies.iter().map(|p| p.1).sum();
                    (twe, twp)
                } else {
                    scratch_vals
                        .par_iter_mut()
                        .enumerate()
                        .for_each(|(c_idx, local_vals)| {
                            local_vals.fill(0.0);
                            let start = c_idx * chunk_sz;
                            let end = (start + chunk_sz).min(n_elems);
                            for e_idx in start..end {
                                if !active[e_idx] {
                                    continue;
                                }
                                let elem = &elems[e_idx];
                                let d_scale = scales[e_idx];
                                let mut u_elem = Vector12::zeros();
                                for (li, &nid) in elem.node_indices.iter().enumerate() {
                                    let d0 = 3 * nid;
                                    u_elem[3 * li] = u_trial[d0];
                                    u_elem[3 * li + 1] = u_trial[d0 + 1];
                                    u_elem[3 * li + 2] = u_trial[d0 + 2];
                                }
                                let (_, k_e, _, _) = elem.evaluate_nonlinear(
                                    &u_elem,
                                    &prev_gp[e_idx],
                                    &mat,
                                    opts.corotated,
                                    opts.include_geometric_stiffness && d_scale >= 0.99,
                                );
                                let k_mult = tangent_scale * d_scale;
                                let slots_e = &elem_slots[e_idx * 144..(e_idx + 1) * 144];
                                for (&vk, &s_u32) in k_e.as_slice().iter().zip(slots_e.iter()) {
                                    let s = s_u32 as usize;
                                    if s < nnz {
                                        local_vals[s] += k_mult * vk;
                                    }
                                }
                            }
                        });
                    (0.0, 0.0)
                };

                let val_slices: Vec<&[f64]> = scratch_vals.iter().map(Vec::as_slice).collect();
                values
                    .par_chunks_mut(4096)
                    .enumerate()
                    .for_each(|(c_idx, out_c)| {
                        let start = c_idx * 4096;
                        for vs in &val_slices {
                            let src = &vs[start..start + out_c.len()];
                            for (o, &v) in out_c.iter_mut().zip(src.iter()) {
                                *o += v;
                            }
                        }
                    });

                if collect_forces {
                    let mut f_int = vec![0.0_f64; n_dofs];
                    for lf in scratch_f.iter() {
                        for (fo, &v) in f_int.iter_mut().zip(lf.iter()) {
                            *fo += v;
                        }
                    }
                    (f_int, new_gp, new_rots, total_we, total_wp)
                } else {
                    (Vec::new(), Vec::new(), Vec::new(), 0.0, 0.0)
                }
            }
            DynamicElements::Tet10(elems) => {
                let mut new_gp = if collect_forces {
                    vec![GaussPointState::default(); n_elems * 4]
                } else {
                    Vec::new()
                };
                let mut new_rots = if collect_forces {
                    vec![eye; n_elems * 4]
                } else {
                    Vec::new()
                };

                let (total_we, total_wp) = if collect_forces {
                    let energies: Vec<(f64, f64)> = scratch_vals
                        .par_iter_mut()
                        .zip(scratch_f.par_iter_mut())
                        .zip(new_gp.par_chunks_mut(chunk_sz * 4))
                        .zip(new_rots.par_chunks_mut(chunk_sz * 4))
                        .enumerate()
                        .map(|(c_idx, (((local_vals, local_f), ngc), nrc))| {
                            local_vals.fill(0.0);
                            local_f.fill(0.0);
                            let start = c_idx * chunk_sz;
                            let end = (start + chunk_sz).min(n_elems);
                            let mut we = 0.0_f64;
                            let mut wp = 0.0_f64;
                            for (idx, e_idx) in (start..end).enumerate() {
                                let base_local = idx * 4;
                                let base_global = e_idx * 4;
                                if !active[e_idx] {
                                    for q in 0..4 {
                                        ngc[base_local + q] = prev_gp[base_global + q];
                                        nrc[base_local + q] = eye;
                                    }
                                    continue;
                                }
                                let elem = &elems[e_idx];
                                let d_scale = scales[e_idx];
                                let mut u_elem = Vector30::zeros();
                                let mut elem_dofs = [0usize; 30];
                                for (li, &nid) in elem.node_indices.iter().enumerate() {
                                    let d0 = 3 * nid;
                                    elem_dofs[3 * li] = d0;
                                    elem_dofs[3 * li + 1] = d0 + 1;
                                    elem_dofs[3 * li + 2] = d0 + 2;
                                    u_elem[3 * li] = u_trial[d0];
                                    u_elem[3 * li + 1] = u_trial[d0 + 1];
                                    u_elem[3 * li + 2] = u_trial[d0 + 2];
                                }
                                let prev4 = [
                                    prev_gp[base_global],
                                    prev_gp[base_global + 1],
                                    prev_gp[base_global + 2],
                                    prev_gp[base_global + 3],
                                ];
                                let (f_e, k_e, rms, rots) = elem.evaluate_nonlinear(
                                    &u_elem,
                                    &prev4,
                                    &mat,
                                    opts.corotated,
                                    opts.include_geometric_stiffness && d_scale >= 0.99,
                                );
                                for q in 0..4 {
                                    ngc[base_local + q] = rms[q].state;
                                    nrc[base_local + q] = matrix3_to_rows(&rots[q]);
                                }
                                for (rm, &gw) in rms.iter().zip(elem.gauss_weights.iter()) {
                                    we += d_scale * rm.elastic_energy_density * gw;
                                    wp += rm.state.plastic_energy_density * gw;
                                }
                                for a in 0..30 {
                                    local_f[elem_dofs[a]] += d_scale * f_e[a];
                                }
                                let k_mult = tangent_scale * d_scale;
                                let slots_e = &elem_slots[e_idx * 900..(e_idx + 1) * 900];
                                for (&vk, &s_u32) in k_e.as_slice().iter().zip(slots_e.iter()) {
                                    let s = s_u32 as usize;
                                    if s < nnz {
                                        local_vals[s] += k_mult * vk;
                                    }
                                }
                            }
                            (we, wp)
                        })
                        .collect();
                    let twe = energies.iter().map(|p| p.0).sum();
                    let twp = energies.iter().map(|p| p.1).sum();
                    (twe, twp)
                } else {
                    scratch_vals
                        .par_iter_mut()
                        .enumerate()
                        .for_each(|(c_idx, local_vals)| {
                            local_vals.fill(0.0);
                            let start = c_idx * chunk_sz;
                            let end = (start + chunk_sz).min(n_elems);
                            for e_idx in start..end {
                                if !active[e_idx] {
                                    continue;
                                }
                                let elem = &elems[e_idx];
                                let d_scale = scales[e_idx];
                                let base_global = e_idx * 4;
                                let mut u_elem = Vector30::zeros();
                                for (li, &nid) in elem.node_indices.iter().enumerate() {
                                    let d0 = 3 * nid;
                                    u_elem[3 * li] = u_trial[d0];
                                    u_elem[3 * li + 1] = u_trial[d0 + 1];
                                    u_elem[3 * li + 2] = u_trial[d0 + 2];
                                }
                                let prev4 = [
                                    prev_gp[base_global],
                                    prev_gp[base_global + 1],
                                    prev_gp[base_global + 2],
                                    prev_gp[base_global + 3],
                                ];
                                let (_, k_e, _, _) = elem.evaluate_nonlinear(
                                    &u_elem,
                                    &prev4,
                                    &mat,
                                    opts.corotated,
                                    opts.include_geometric_stiffness && d_scale >= 0.99,
                                );
                                let k_mult = tangent_scale * d_scale;
                                let slots_e = &elem_slots[e_idx * 900..(e_idx + 1) * 900];
                                for (&vk, &s_u32) in k_e.as_slice().iter().zip(slots_e.iter()) {
                                    let s = s_u32 as usize;
                                    if s < nnz {
                                        local_vals[s] += k_mult * vk;
                                    }
                                }
                            }
                        });
                    (0.0, 0.0)
                };

                let val_slices: Vec<&[f64]> = scratch_vals.iter().map(Vec::as_slice).collect();
                values
                    .par_chunks_mut(4096)
                    .enumerate()
                    .for_each(|(c_idx, out_c)| {
                        let start = c_idx * 4096;
                        for vs in &val_slices {
                            let src = &vs[start..start + out_c.len()];
                            for (o, &v) in out_c.iter_mut().zip(src.iter()) {
                                *o += v;
                            }
                        }
                    });

                if collect_forces {
                    let mut f_int = vec![0.0_f64; n_dofs];
                    for lf in scratch_f.iter() {
                        for (fo, &v) in f_int.iter_mut().zip(lf.iter()) {
                            *fo += v;
                        }
                    }
                    (f_int, new_gp, new_rots, total_we, total_wp)
                } else {
                    (Vec::new(), Vec::new(), Vec::new(), 0.0, 0.0)
                }
            }
        };

        for &(s, wv) in &self.mass_slots {
            values[s as usize] += m_scale * wv;
        }
        if ck_scale.abs() > 0.0 {
            for &(s, wv) in &self.rayleigh_slots {
                values[s as usize] += ck_scale * wv;
            }
        }

        let forces = if collect_forces {
            Some((f_out, new_gp, new_rots, total_we, total_wp))
        } else {
            None
        };
        (forces, k_eff)
    }
}

/// Projects point `p` onto an analytical rigid surface, returning `(signed_gap, outward_normal)`.
fn project_onto_rigid(p: [f64; 3], surface: AnalyticalRigidSurface) -> (f64, Vector3<f64>) {
    let vp = Vector3::from(p);
    match surface {
        AnalyticalRigidSurface::Plane { origin, normal } => {
            let n_raw = Vector3::from(normal);
            let n = if n_raw.norm() > 1e-12 {
                n_raw.normalize()
            } else {
                Vector3::new(0.0, 1.0, 0.0)
            };
            let gap = (vp - Vector3::from(origin)).dot(&n);
            (gap, n)
        }
        AnalyticalRigidSurface::Cylinder {
            origin,
            axis,
            radius,
        } => {
            let o = Vector3::from(origin);
            let a_raw = Vector3::from(axis);
            let a = if a_raw.norm() > 1e-12 {
                a_raw.normalize()
            } else {
                Vector3::new(0.0, 0.0, 1.0)
            };
            let rel = vp - o;
            let radial = rel - a * rel.dot(&a);
            let dist = radial.norm();
            let n = if dist > 1e-12 {
                radial / dist
            } else {
                Vector3::new(1.0, 0.0, 0.0)
            };
            (dist - radius, n)
        }
    }
}

/// Key identifying a specific contact slave node on a contact pair pass:
/// `(pair_index, slave_body_index, slave_node_index)`.
type ContactOffsetKey = (usize, usize, usize);

/// Runtime state tracking initial geometric contact overlap detected at $t = 0$ (`P5-T23`).
#[derive(Debug, Clone, Default)]
struct InitialContactOverlapState {
    mode: InitialContactOverlapMode,
    /// Per-node base gap offset $\Delta g_0 \ge 0$ (m).
    offsets: BTreeMap<ContactOffsetKey, f64>,
    /// Number of slave nodes with raw geometric penetration $g_0 < -10^{-12}\text{ m}$ at $t = 0$.
    overlapping_node_count: usize,
    /// Maximum raw geometric penetration $(-g_0)^+$ detected at $t = 0$ (m).
    max_initial_penetration_m: f64,
}

impl InitialContactOverlapState {
    #[inline]
    fn effective_offset(&self, key: ContactOffsetKey, time_s: f64, dt_initial_s: f64) -> f64 {
        let Some(&base) = self.offsets.get(&key) else {
            return 0.0;
        };
        if base <= 0.0 {
            return 0.0;
        }
        match self.mode {
            InitialContactOverlapMode::Offset => base,
            InitialContactOverlapMode::RampIn { duration_s } => {
                let dur = if duration_s.is_finite() && duration_s > 0.0 {
                    duration_s
                } else {
                    dt_initial_s.max(1e-9)
                };
                if time_s <= 0.0 {
                    base
                } else if time_s >= dur {
                    0.0
                } else {
                    let s = (time_s / dur).clamp(0.0, 1.0);
                    let ramp = 0.5 * (1.0 - (std::f64::consts::PI * s).cos());
                    base * (1.0 - ramp)
                }
            }
            InitialContactOverlapMode::Strict => 0.0,
        }
    }
}

/// Scans all contact pairs at $t = 0$ (using already-updated `body.surface` positions) to detect
/// artifactual initial mesh overlaps ($g_0 < 0$) and initialize per-node gap offsets (`P5-T23`).
fn detect_initial_contact_overlaps(
    bodies: &[BodyRuntime],
    pairs: &[ContactPairSpec],
    opts: &HhtOptions,
) -> InitialContactOverlapState {
    let mut state = InitialContactOverlapState {
        mode: opts.initial_overlap_mode,
        offsets: BTreeMap::new(),
        overlapping_node_count: 0,
        max_initial_penetration_m: 0.0,
    };
    if pairs.is_empty() {
        return state;
    }

    let record_offsets = !matches!(opts.initial_overlap_mode, InitialContactOverlapMode::Strict);

    for (pair_idx, pair) in pairs.iter().enumerate() {
        match pair {
            ContactPairSpec::DeformableToRigid {
                body_idx,
                surface,
                slave_nodes,
                search_distance,
                ..
            } => {
                let b = *body_idx;
                if b >= bodies.len() {
                    continue;
                }
                let surf = &bodies[b].surface;
                let h = surf.char_edge_len.max(1e-5);
                let max_search = search_distance.unwrap_or(2.0 * h);
                let delta_smooth = 1e-3 * h;
                let candidates: &[usize] = match slave_nodes {
                    Some(list) => list.as_slice(),
                    None => surf.surface_nodes.as_slice(),
                };
                for &nid in candidates {
                    if !bodies[b].active_nodes.get(nid).copied().unwrap_or(false) {
                        continue;
                    }
                    let p = surf.current_positions[nid];
                    let (raw_gap, _) = project_onto_rigid(p, *surface);
                    if raw_gap.abs() > max_search || raw_gap >= delta_smooth {
                        continue;
                    }
                    if raw_gap < -1e-12 {
                        state.overlapping_node_count += 1;
                        state.max_initial_penetration_m =
                            state.max_initial_penetration_m.max(-raw_gap);
                    }
                    if record_offsets {
                        let off = (delta_smooth * (1.0 + 1e-12) - raw_gap).max(0.0);
                        if off > 1e-12 {
                            state.offsets.insert((pair_idx, b, nid), off);
                        }
                    }
                }
            }
            ContactPairSpec::DeformablePair {
                body_a,
                body_b,
                symmetric,
                slave_a_nodes,
                slave_b_nodes,
                search_distance,
                max_normal_dot,
                ..
            } => {
                if *body_a >= bodies.len() || *body_b >= bodies.len() {
                    continue;
                }
                let is_self_contact = body_a == body_b;
                let passes: Vec<(usize, usize, Option<&Vec<usize>>)> = if is_self_contact {
                    vec![(*body_a, *body_b, slave_a_nodes.as_ref())]
                } else if *symmetric {
                    vec![
                        (*body_a, *body_b, slave_a_nodes.as_ref()),
                        (*body_b, *body_a, slave_b_nodes.as_ref()),
                    ]
                } else {
                    vec![(*body_a, *body_b, slave_a_nodes.as_ref())]
                };

                for (sb, mb, slave_filter) in passes {
                    let s_surf = &bodies[sb].surface;
                    let m_surf = &bodies[mb].surface;
                    let h = s_surf.char_edge_len.min(m_surf.char_edge_len).max(1e-5);
                    let max_search = search_distance.unwrap_or(2.0 * h);
                    let max_ndot =
                        max_normal_dot.unwrap_or(if is_self_contact { -0.10 } else { 0.35 });
                    let min_self_ref_dist = (2.6 * h).max(max_search * 1.15);
                    let self_contact_params = SelfContactSearchParams {
                        max_search_dist: max_search,
                        min_ref_dist: min_self_ref_dist,
                        max_normal_dot: max_ndot,
                    };
                    let delta_smooth = 1e-3 * h;
                    let candidates: &[usize] = match slave_filter {
                        Some(list) => list.as_slice(),
                        None => s_surf.surface_nodes.as_slice(),
                    };
                    let ref_nodes_sb = &bodies[sb].mesh.nodes;

                    for &snid in candidates {
                        if !bodies[sb].active_nodes.get(snid).copied().unwrap_or(false) {
                            continue;
                        }
                        let p = s_surf.current_positions[snid];
                        let s_norm = s_surf.vertex_normals.get(snid).copied();
                        let proj = if is_self_contact {
                            m_surf.closest_point_signed_self_contact(
                                snid,
                                p,
                                ref_nodes_sb[snid].position,
                                ref_nodes_sb,
                                s_norm,
                                self_contact_params,
                            )
                        } else {
                            m_surf.closest_point_signed(p, s_norm, max_search, max_ndot)
                        };
                        let Some(proj) = proj else {
                            continue;
                        };
                        if proj.signed_gap >= delta_smooth {
                            continue;
                        }
                        if proj.signed_gap < -1e-12 {
                            state.overlapping_node_count += 1;
                            state.max_initial_penetration_m =
                                state.max_initial_penetration_m.max(-proj.signed_gap);
                        }
                        if record_offsets {
                            let off = (delta_smooth * (1.0 + 1e-12) - proj.signed_gap).max(0.0);
                            if off > 1e-12 {
                                state.offsets.insert((pair_idx, sb, snid), off);
                            }
                        }
                    }
                }
            }
        }
    }

    state
}

/// Monotonically shrinks `InitialContactOverlapMode::Offset` gap offsets after an accepted step
/// whenever a previously overlapping slave node separates from the opposing surface, preserving
/// $C^1$ force/stiffness continuity ($g_{\text{eff}} \ge \delta_{\text{smooth}} \implies p_n = 0, p'_n = 0$) (`P5-T23`).
fn decay_initial_contact_overlaps_after_step(
    bodies: &[BodyRuntime],
    pairs: &[ContactPairSpec],
    overlap_state: &mut InitialContactOverlapState,
) {
    if !matches!(overlap_state.mode, InitialContactOverlapMode::Offset)
        || overlap_state.offsets.is_empty()
    {
        return;
    }

    overlap_state.offsets.retain(|&(pair_idx, sb, snid), off| {
        if *off <= 1e-12 || pair_idx >= pairs.len() || sb >= bodies.len() {
            return false;
        }
        if !bodies[sb].active_nodes.get(snid).copied().unwrap_or(false) {
            return false;
        }
        match &pairs[pair_idx] {
            ContactPairSpec::DeformableToRigid {
                body_idx,
                surface,
                search_distance,
                ..
            } => {
                if *body_idx != sb {
                    return false;
                }
                let surf = &bodies[sb].surface;
                let h = surf.char_edge_len.max(1e-5);
                let max_search = search_distance.unwrap_or(2.0 * h);
                let delta_smooth = 1e-3 * h;
                let p = surf.current_positions[snid];
                let (raw_gap, _) = project_onto_rigid(p, *surface);
                if raw_gap.abs() > max_search {
                    return false;
                }
                let needed = (delta_smooth * (1.0 + 1e-12) - raw_gap).max(0.0);
                if needed < *off {
                    *off = needed;
                }
                *off > 1e-12
            }
            ContactPairSpec::DeformablePair {
                body_a,
                body_b,
                search_distance,
                max_normal_dot,
                ..
            } => {
                let is_self_contact = body_a == body_b;
                let mb = if sb == *body_a {
                    *body_b
                } else if sb == *body_b {
                    *body_a
                } else {
                    return false;
                };
                if mb >= bodies.len() {
                    return false;
                }
                let s_surf = &bodies[sb].surface;
                let m_surf = &bodies[mb].surface;
                let h = s_surf.char_edge_len.min(m_surf.char_edge_len).max(1e-5);
                let max_search = search_distance.unwrap_or(2.0 * h);
                let max_ndot =
                    max_normal_dot.unwrap_or(if is_self_contact { -0.10 } else { 0.35 });
                let min_self_ref_dist = (2.6 * h).max(max_search * 1.15);
                let delta_smooth = 1e-3 * h;
                let p = s_surf.current_positions[snid];
                let s_norm = s_surf.vertex_normals.get(snid).copied();
                let proj = if is_self_contact {
                    m_surf.closest_point_signed_self_contact(
                        snid,
                        p,
                        bodies[sb].mesh.nodes[snid].position,
                        &bodies[sb].mesh.nodes,
                        s_norm,
                        SelfContactSearchParams {
                            max_search_dist: max_search,
                            min_ref_dist: min_self_ref_dist,
                            max_normal_dot: max_ndot,
                        },
                    )
                } else {
                    m_surf.closest_point_signed(p, s_norm, max_search, max_ndot)
                };
                match proj {
                    Some(proj) => {
                        let needed = (delta_smooth * (1.0 + 1e-12) - proj.signed_gap).max(0.0);
                        if needed < *off {
                            *off = needed;
                        }
                        *off > 1e-12
                    }
                    None => false,
                }
            }
        }
    });
}

/// Evaluates penalty normal + tangential dry-Coulomb contact forces and symmetric PSD contact tangent
/// contributions across all active contact pairs. Contact resisting forces are added directly into
/// `f_int_bodies` (consistent with $\mathbf{R} = \mathbf{f}_{\text{ext}} - \mathbf{M}\mathbf{a} - \mathbf{f}_{\text{resisting}}$).
/// Snapshot of an active/near-active deformable-to-deformable contact master-facet projection,
/// used to freeze facet-edge switching during late Newton polishing iterations (`iter >= 6`)
/// so coarse faceted meshes (e.g. voxel-snapped gear teeth) converge quadratically without
/// active-set 2-cycles (`P5-T14`).
#[derive(Debug, Clone)]
struct FrozenDeformableContact {
    pair_idx: usize,
    slave_body: usize,
    master_body: usize,
    slave_node: usize,
    master_nodes: [usize; 3],
    barycentric: [f64; 3],
    normal: [f64; 3],
    area: f64,
    eps_n: f64,
    eps_t: f64,
    delta_smooth: f64,
    gap_offset: f64,
    gap_bias: f64,
    friction_coeff: f64,
}

#[allow(clippy::too_many_arguments)]
fn evaluate_dynamic_contacts(
    bodies: &[BodyRuntime],
    pairs: &[ContactPairSpec],
    u_trial: &[Vec<f64>],
    v_trial: &[Vec<f64>],
    dt: f64,
    c1_vel: f64,
    eval_time_s: f64,
    opts: &HhtOptions,
    overlap_state: Option<&InitialContactOverlapState>,
    dof_maps: &[Vec<DynDofMap>],
    assemble_tangent: bool,
    tangent_scale: f64,
    f_resisting: &mut [Vec<f64>],
    row_entries: &mut [Vec<(usize, f64)>],
    frozen_deformable: Option<&[FrozenDeformableContact]>,
    mut capture_frozen: Option<&mut Vec<FrozenDeformableContact>>,
) -> (Vec<DynamicContactForce>, f64) {
    if pairs.is_empty() {
        return (Vec::new(), 0.0);
    }

    let need_surfaces = frozen_deformable.is_none()
        || pairs
            .iter()
            .any(|p| matches!(p, ContactPairSpec::DeformableToRigid { .. }));

    // Build updated deformed surfaces in parallel across bodies only when fresh BVH projection or rigid contact is needed
    let surfaces: Vec<DeformedSurfaceMesh> = if need_surfaces {
        if bodies.len() >= 2 {
            bodies
                .par_iter()
                .enumerate()
                .map(|(b, body)| {
                    let mut surf = body.surface.clone();
                    surf.update_from_displacements(&body.mesh, &u_trial[b]);
                    surf
                })
                .collect()
        } else {
            bodies
                .iter()
                .enumerate()
                .map(|(b, body)| {
                    let mut surf = body.surface.clone();
                    surf.update_from_displacements(&body.mesh, &u_trial[b]);
                    surf
                })
                .collect()
        }
    } else {
        Vec::new()
    };

    let mut contact_forces = Vec::new();
    let mut contact_strain_energy = 0.0_f64;

    // Fast $C^1$-smooth evaluation of frozen deformable-to-deformable contact pairs (when active)
    if let Some(frozen_list) = frozen_deformable {
        for fc in frozen_list {
            let sb = fc.slave_body;
            let mb = fc.master_body;
            let snid = fc.slave_node;
            if !bodies[sb].active_nodes.get(snid).copied().unwrap_or(false) {
                continue;
            }
            let x0_s = bodies[sb].mesh.nodes[snid].position;
            let p = [
                x0_s[0] + u_trial[sb][3 * snid],
                x0_s[1] + u_trial[sb][3 * snid + 1],
                x0_s[2] + u_trial[sb][3 * snid + 2],
            ];
            let mut x_m = [0.0_f64; 3];
            for k in 0..3 {
                let mn = fc.master_nodes[k];
                let xi = fc.barycentric[k];
                let x0_m = bodies[mb].mesh.nodes[mn].position;
                x_m[0] += xi * (x0_m[0] + u_trial[mb][3 * mn]);
                x_m[1] += xi * (x0_m[1] + u_trial[mb][3 * mn + 1]);
                x_m[2] += xi * (x0_m[2] + u_trial[mb][3 * mn + 2]);
            }
            let n = Vector3::from(fc.normal);
            let raw_gap = (p[0] - x_m[0]) * n.x
                + (p[1] - x_m[1]) * n.y
                + (p[2] - x_m[2]) * n.z
                + fc.gap_bias;
            let gap = raw_gap + fc.gap_offset;
            if gap >= fc.delta_smooth {
                continue;
            }
            let (pen, p_n, k_n_eff, e_c) = if gap < 0.0 {
                let pen = -gap;
                (
                    pen,
                    fc.eps_n * (0.5 * fc.delta_smooth + pen),
                    fc.eps_n,
                    fc.eps_n
                        * fc.area
                        * (0.5 * pen * pen
                            + 0.5 * fc.delta_smooth * pen
                            + fc.delta_smooth * fc.delta_smooth / 6.0),
                )
            } else {
                let s = fc.delta_smooth - gap;
                let ratio = s / fc.delta_smooth;
                (
                    0.0,
                    0.5 * fc.eps_n * s * ratio,
                    fc.eps_n * ratio,
                    fc.eps_n * fc.area * s * s * s / (6.0 * fc.delta_smooth),
                )
            };
            let f_n_mag = p_n * fc.area;
            contact_strain_energy += e_c;

            let v_s = Vector3::new(
                v_trial[sb][3 * snid],
                v_trial[sb][3 * snid + 1],
                v_trial[sb][3 * snid + 2],
            );
            let mut v_m = Vector3::zeros();
            for k in 0..3 {
                let mn = fc.master_nodes[k];
                let xi = fc.barycentric[k];
                v_m += Vector3::new(
                    v_trial[mb][3 * mn],
                    v_trial[mb][3 * mn + 1],
                    v_trial[mb][3 * mn + 2],
                ) * xi;
            }
            let v_rel = v_s - v_m;
            let v_t = v_rel - n * v_rel.dot(&n);
            let mut f_t = Vector3::zeros();
            let mut k_t_mat = Matrix3::zeros();
            if fc.friction_coeff > 1e-12 && f_n_mag > 0.0 {
                let f_t_trial = -v_t * (fc.eps_t * fc.area * dt);
                let tau_mag = f_t_trial.norm();
                let tau_max = fc.friction_coeff * f_n_mag;
                let p_tang = Matrix3::identity() - n * n.transpose();
                if tau_mag <= tau_max {
                    f_t = f_t_trial;
                    k_t_mat = p_tang * (fc.eps_t * fc.area * dt * c1_vel);
                } else if tau_mag > 1e-18 {
                    let d_hat = f_t_trial / tau_mag;
                    f_t = d_hat * tau_max;
                    let p_ortho = p_tang - d_hat * d_hat.transpose();
                    k_t_mat = p_ortho * (fc.eps_t * fc.area * dt * c1_vel * (tau_max / tau_mag));
                }
            }

            let f_c = n * f_n_mag + f_t;
            let sd0 = 3 * snid;
            f_resisting[sb][sd0] -= f_c.x;
            f_resisting[sb][sd0 + 1] -= f_c.y;
            f_resisting[sb][sd0 + 2] -= f_c.z;
            for k in 0..3 {
                let mn = fc.master_nodes[k];
                let xi = fc.barycentric[k];
                let md0 = 3 * mn;
                f_resisting[mb][md0] += xi * f_c.x;
                f_resisting[mb][md0 + 1] += xi * f_c.y;
                f_resisting[mb][md0 + 2] += xi * f_c.z;
            }

            if assemble_tangent {
                let weights = [
                    (sb, snid, 1.0_f64),
                    (mb, fc.master_nodes[0], -fc.barycentric[0]),
                    (mb, fc.master_nodes[1], -fc.barycentric[1]),
                    (mb, fc.master_nodes[2], -fc.barycentric[2]),
                ];
                let k_c = ((n * n.transpose()) * (k_n_eff * fc.area) + k_t_mat) * tangent_scale;
                for &(ba, na, wa) in &weights {
                    if wa.abs() <= 1e-14 {
                        continue;
                    }
                    let da0 = 3 * na;
                    for i in 0..3 {
                        if let Some((fi, w_da)) = dof_maps[ba][da0 + i].reduced_and_weight() {
                            let row_vec = &mut row_entries[fi];
                            for &(bb, nb, wb) in &weights {
                                if wb.abs() <= 1e-14 {
                                    continue;
                                }
                                let db0 = 3 * nb;
                                for j in 0..3 {
                                    if let Some((fj, w_db)) =
                                        dof_maps[bb][db0 + j].reduced_and_weight()
                                    {
                                        let val = wa * wb * w_da * w_db * k_c[(i, j)];
                                        if val.abs() > 1e-25 {
                                            row_vec.push((fj, val));
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }

            contact_forces.push(DynamicContactForce {
                pair_index: fc.pair_idx,
                slave_body: sb,
                master_body: Some(mb),
                point_m: p,
                normal: fc.normal,
                normal_force_n: f_n_mag,
                tangential_force_n: [f_t.x, f_t.y, f_t.z],
                penetration_m: pen,
            });
        }
    }

    for (pair_idx, pair) in pairs.iter().enumerate() {
        match pair {
            ContactPairSpec::DeformableToRigid {
                body_idx,
                surface,
                friction_coeff,
                slave_nodes,
                search_distance,
            } => {
                let b = *body_idx;
                if b >= bodies.len() {
                    continue;
                }
                let surf = &surfaces[b];
                let h = surf.char_edge_len.max(1e-5);
                let eps_n = opts.contact_penalty_scale * bodies[b].material.youngs_modulus_pa / h;
                let eps_t = 0.05 * eps_n;
                let max_search = search_distance.unwrap_or(2.0 * h);
                let candidates: Vec<usize> = match slave_nodes {
                    Some(list) => list.clone(),
                    None => surf.surface_nodes.clone(),
                };

                let delta_smooth = 1e-3 * h;
                for nid in candidates {
                    if !bodies[b].active_nodes.get(nid).copied().unwrap_or(false) {
                        continue;
                    }
                    let p = surf.current_positions[nid];
                    let (raw_gap, n) = project_onto_rigid(p, *surface);
                    if raw_gap.abs() > max_search {
                        continue;
                    }
                    let gap_offset = overlap_state
                        .map(|s| s.effective_offset((pair_idx, b, nid), eval_time_s, opts.dt_initial_s))
                        .unwrap_or(0.0);
                    let gap = raw_gap + gap_offset;
                    if gap >= delta_smooth {
                        continue;
                    }
                    let area = surf.contact_nodal_area(nid, n).max(h * h * 1e-3);
                    // C1-continuous quadratic-to-linear penalty regularization eliminating active-set chatter
                    let (pen, p_n, k_n_eff, e_c) = if gap < 0.0 {
                        let pen = -gap;
                        (
                            pen,
                            eps_n * (0.5 * delta_smooth + pen),
                            eps_n,
                            eps_n * area * (0.5 * pen * pen + 0.5 * delta_smooth * pen + delta_smooth * delta_smooth / 6.0),
                        )
                    } else {
                        let s = delta_smooth - gap;
                        let ratio = s / delta_smooth;
                        (
                            0.0,
                            0.5 * eps_n * s * ratio,
                            eps_n * ratio,
                            eps_n * area * s * s * s / (6.0 * delta_smooth),
                        )
                    };
                    let f_n_mag = p_n * area;
                    contact_strain_energy += e_c;

                    // Tangential friction resisting relative slip + consistent symmetric PSD tangent
                    let v_node = Vector3::new(
                        v_trial[b][3 * nid],
                        v_trial[b][3 * nid + 1],
                        v_trial[b][3 * nid + 2],
                    );
                    let v_t = v_node - n * v_node.dot(&n);
                    let mut f_t = Vector3::zeros();
                    let mut k_t_mat = Matrix3::zeros();
                    if *friction_coeff > 1e-12 && f_n_mag > 0.0 {
                        let f_t_trial = -v_t * (eps_t * area * dt);
                        let tau_mag = f_t_trial.norm();
                        let tau_max = friction_coeff * f_n_mag;
                        let p_tang = Matrix3::identity() - n * n.transpose();
                        if tau_mag <= tau_max {
                            f_t = f_t_trial;
                            k_t_mat = p_tang * (eps_t * area * dt * c1_vel);
                        } else if tau_mag > 1e-18 {
                            let d_hat = f_t_trial / tau_mag;
                            f_t = d_hat * tau_max;
                            let p_ortho = p_tang - d_hat * d_hat.transpose();
                            k_t_mat = p_ortho * (eps_t * area * dt * c1_vel * (tau_max / tau_mag));
                        }
                    }

                    // Contact pushes slave along +n => resisting force on slave = -(f_n * n + f_t)
                    let f_contact_on_slave = n * f_n_mag + f_t;
                    let d0 = 3 * nid;
                    f_resisting[b][d0] -= f_contact_on_slave.x;
                    f_resisting[b][d0 + 1] -= f_contact_on_slave.y;
                    f_resisting[b][d0 + 2] -= f_contact_on_slave.z;

                    if assemble_tangent {
                        let k_c = ((n * n.transpose()) * (k_n_eff * area) + k_t_mat) * tangent_scale;
                        for i in 0..3 {
                            if let Some((fi, wi)) = dof_maps[b][d0 + i].reduced_and_weight() {
                                let row_vec = &mut row_entries[fi];
                                for j in 0..3 {
                                    if let Some((fj, wj)) = dof_maps[b][d0 + j].reduced_and_weight() {
                                        let val = wi * wj * k_c[(i, j)];
                                        if val.abs() > 1e-25 {
                                            row_vec.push((fj, val));
                                        }
                                    }
                                }
                            }
                        }
                    }

                    contact_forces.push(DynamicContactForce {
                        pair_index: pair_idx,
                        slave_body: b,
                        master_body: None,
                        point_m: p,
                        normal: [n.x, n.y, n.z],
                        normal_force_n: f_n_mag,
                        tangential_force_n: [f_t.x, f_t.y, f_t.z],
                        penetration_m: pen,
                    });
                }
            }
            ContactPairSpec::DeformablePair {
                body_a,
                body_b,
                friction_coeff,
                symmetric,
                slave_a_nodes,
                slave_b_nodes,
                search_distance,
                max_normal_dot,
            } => {
                if frozen_deformable.is_some()
                    || *body_a >= bodies.len()
                    || *body_b >= bodies.len()
                {
                    continue;
                }
                let is_self_contact = body_a == body_b;
                // Both self-contact (every opposing pair visited twice within the single pass)
                // and symmetric two-body contact (A->B and B->A passes) split force weight 0.5 each.
                let pass_weight = if is_self_contact || *symmetric {
                    0.5
                } else {
                    1.0
                };
                let passes: Vec<(usize, usize, Option<&Vec<usize>>)> = if is_self_contact {
                    vec![(*body_a, *body_b, slave_a_nodes.as_ref())]
                } else if *symmetric {
                    vec![
                        (*body_a, *body_b, slave_a_nodes.as_ref()),
                        (*body_b, *body_a, slave_b_nodes.as_ref()),
                    ]
                } else {
                    vec![(*body_a, *body_b, slave_a_nodes.as_ref())]
                };

                let e_eff = bodies[*body_a]
                    .material
                    .youngs_modulus_pa
                    .min(bodies[*body_b].material.youngs_modulus_pa);

                for (sb, mb, slave_filter) in passes {
                    let s_surf = &surfaces[sb];
                    let m_surf = &surfaces[mb];
                    let h = s_surf.char_edge_len.min(m_surf.char_edge_len).max(1e-5);
                    let eps_n = opts.contact_penalty_scale * e_eff / h;
                    let eps_t = 0.05 * eps_n;
                    let max_search = search_distance.unwrap_or(2.0 * h);
                    let max_ndot = max_normal_dot.unwrap_or(if is_self_contact { -0.10 } else { 0.35 });
                    let min_self_ref_dist = (2.6 * h).max(max_search * 1.15);
                    let self_contact_params = SelfContactSearchParams {
                        max_search_dist: max_search,
                        min_ref_dist: min_self_ref_dist,
                        max_normal_dot: max_ndot,
                    };

                    let candidates: Vec<usize> = match slave_filter {
                        Some(list) => list.clone(),
                        None => s_surf.surface_nodes.clone(),
                    };

                    let delta_smooth = 1e-3 * h;
                    let active_nodes_sb = &bodies[sb].active_nodes;
                    let ref_nodes_sb = &bodies[sb].mesh.nodes;
                    let proj_hits: Vec<(usize, [f64; 3], crate::contact::SurfaceContactProjection, f64)> =
                        if candidates.len() >= 128 {
                            candidates
                                .par_iter()
                                .filter_map(|&snid| {
                                    if !active_nodes_sb.get(snid).copied().unwrap_or(false) {
                                        return None;
                                    }
                                    let p = s_surf.current_positions[snid];
                                    let s_norm = s_surf.vertex_normals.get(snid).copied();
                                    let proj = if is_self_contact {
                                        m_surf.closest_point_signed_self_contact(
                                            snid,
                                            p,
                                            ref_nodes_sb[snid].position,
                                            ref_nodes_sb,
                                            s_norm,
                                            self_contact_params,
                                        )?
                                    } else {
                                        m_surf.closest_point_signed(
                                            p,
                                            s_norm,
                                            max_search,
                                            max_ndot,
                                        )?
                                    };
                                    if proj.signed_gap >= 2.0 * delta_smooth {
                                        return None;
                                    }
                                    let n = Vector3::from(proj.normal);
                                    let area = (s_surf.contact_nodal_area(snid, n) * pass_weight)
                                        .max(h * h * 1e-4);
                                    Some((snid, p, proj, area))
                                })
                                .collect()
                        } else {
                            candidates
                                .iter()
                                .filter_map(|&snid| {
                                    if !active_nodes_sb.get(snid).copied().unwrap_or(false) {
                                        return None;
                                    }
                                    let p = s_surf.current_positions[snid];
                                    let s_norm = s_surf.vertex_normals.get(snid).copied();
                                    let proj = if is_self_contact {
                                        m_surf.closest_point_signed_self_contact(
                                            snid,
                                            p,
                                            ref_nodes_sb[snid].position,
                                            ref_nodes_sb,
                                            s_norm,
                                            self_contact_params,
                                        )?
                                    } else {
                                        m_surf.closest_point_signed(
                                            p,
                                            s_norm,
                                            max_search,
                                            max_ndot,
                                        )?
                                    };
                                    if proj.signed_gap >= 2.0 * delta_smooth {
                                        return None;
                                    }
                                    let n = Vector3::from(proj.normal);
                                    let area = (s_surf.contact_nodal_area(snid, n) * pass_weight)
                                        .max(h * h * 1e-4);
                                    Some((snid, p, proj, area))
                                })
                                .collect()
                        };

                    for (snid, p, proj, area) in proj_hits {
                        let n = Vector3::from(proj.normal);
                        let gap_offset = overlap_state
                            .map(|s| {
                                s.effective_offset(
                                    (pair_idx, sb, snid),
                                    eval_time_s,
                                    opts.dt_initial_s,
                                )
                            })
                            .unwrap_or(0.0);
                        let gap = proj.signed_gap + gap_offset;
                        if gap < 2.0 * delta_smooth {
                            if let Some(ref mut buf) = capture_frozen {
                                let dot_gap = (p[0] - proj.closest_point[0]) * n.x
                                    + (p[1] - proj.closest_point[1]) * n.y
                                    + (p[2] - proj.closest_point[2]) * n.z;
                                buf.push(FrozenDeformableContact {
                                    pair_idx,
                                    slave_body: sb,
                                    master_body: mb,
                                    slave_node: snid,
                                    master_nodes: proj.master_nodes,
                                    barycentric: proj.barycentric,
                                    normal: proj.normal,
                                    area,
                                    eps_n,
                                    eps_t,
                                    delta_smooth,
                                    gap_offset,
                                    gap_bias: if sb == mb {
                                        0.0
                                    } else {
                                        proj.signed_gap - dot_gap
                                    },
                                    friction_coeff: *friction_coeff,
                                });
                            }
                        }
                        if gap >= delta_smooth {
                            continue;
                        }
                        let (pen, p_n, k_n_eff, e_c) = if gap < 0.0 {
                            let pen = -gap;
                            (
                                pen,
                                eps_n * (0.5 * delta_smooth + pen),
                                eps_n,
                                eps_n * area * (0.5 * pen * pen + 0.5 * delta_smooth * pen + delta_smooth * delta_smooth / 6.0),
                            )
                        } else {
                            let s = delta_smooth - gap;
                            let ratio = s / delta_smooth;
                            (
                                0.0,
                                0.5 * eps_n * s * ratio,
                                eps_n * ratio,
                                eps_n * area * s * s * s / (6.0 * delta_smooth),
                            )
                        };
                        let f_n_mag = p_n * area;
                        contact_strain_energy += e_c;

                        // Relative tangential velocity at contact point
                        let v_s = Vector3::new(
                            v_trial[sb][3 * snid],
                            v_trial[sb][3 * snid + 1],
                            v_trial[sb][3 * snid + 2],
                        );
                        let mut v_m = Vector3::zeros();
                        for k in 0..3 {
                            let mn = proj.master_nodes[k];
                            let xi = proj.barycentric[k];
                            v_m += Vector3::new(
                                v_trial[mb][3 * mn],
                                v_trial[mb][3 * mn + 1],
                                v_trial[mb][3 * mn + 2],
                            ) * xi;
                        }
                        let v_rel = v_s - v_m;
                        let v_t = v_rel - n * v_rel.dot(&n);
                        let mut f_t = Vector3::zeros();
                        let mut k_t_mat = Matrix3::zeros();
                        if *friction_coeff > 1e-12 && f_n_mag > 0.0 {
                            let f_t_trial = -v_t * (eps_t * area * dt);
                            let tau_mag = f_t_trial.norm();
                            let tau_max = friction_coeff * f_n_mag;
                            let p_tang = Matrix3::identity() - n * n.transpose();
                            if tau_mag <= tau_max {
                                f_t = f_t_trial;
                                k_t_mat = p_tang * (eps_t * area * dt * c1_vel);
                            } else if tau_mag > 1e-18 {
                                let d_hat = f_t_trial / tau_mag;
                                f_t = d_hat * tau_max;
                                let p_ortho = p_tang - d_hat * d_hat.transpose();
                                k_t_mat =
                                    p_ortho * (eps_t * area * dt * c1_vel * (tau_max / tau_mag));
                            }
                        }

                        // Action-reaction: +f_c on slave, -xi_k * f_c on master nodes
                        let f_c = n * f_n_mag + f_t;
                        let sd0 = 3 * snid;
                        f_resisting[sb][sd0] -= f_c.x;
                        f_resisting[sb][sd0 + 1] -= f_c.y;
                        f_resisting[sb][sd0 + 2] -= f_c.z;
                        for k in 0..3 {
                            let mn = proj.master_nodes[k];
                            let xi = proj.barycentric[k];
                            let md0 = 3 * mn;
                            f_resisting[mb][md0] += xi * f_c.x;
                            f_resisting[mb][md0 + 1] += xi * f_c.y;
                            f_resisting[mb][md0 + 2] += xi * f_c.z;
                        }

                        if assemble_tangent {
                            let weights = [
                                (sb, snid, 1.0_f64),
                                (mb, proj.master_nodes[0], -proj.barycentric[0]),
                                (mb, proj.master_nodes[1], -proj.barycentric[1]),
                                (mb, proj.master_nodes[2], -proj.barycentric[2]),
                            ];
                            let k_c =
                                ((n * n.transpose()) * (k_n_eff * area) + k_t_mat) * tangent_scale;
                            for &(ba, na, wa) in &weights {
                                if wa.abs() <= 1e-14 {
                                    continue;
                                }
                                let da0 = 3 * na;
                                for i in 0..3 {
                                    if let Some((fi, w_da)) =
                                        dof_maps[ba][da0 + i].reduced_and_weight()
                                    {
                                        let row_vec = &mut row_entries[fi];
                                        for &(bb, nb, wb) in &weights {
                                            if wb.abs() <= 1e-14 {
                                                continue;
                                            }
                                            let db0 = 3 * nb;
                                            for j in 0..3 {
                                                if let Some((fj, w_db)) =
                                                    dof_maps[bb][db0 + j].reduced_and_weight()
                                                {
                                                    let val =
                                                        wa * wb * w_da * w_db * k_c[(i, j)];
                                                    if val.abs() > 1e-25 {
                                                        row_vec.push((fj, val));
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }

                        contact_forces.push(DynamicContactForce {
                            pair_index: pair_idx,
                            slave_body: sb,
                            master_body: Some(mb),
                            point_m: p,
                            normal: [n.x, n.y, n.z],
                            normal_force_n: f_n_mag,
                            tangential_force_n: [f_t.x, f_t.y, f_t.z],
                            penetration_m: pen,
                        });
                    }
                }
            }
        }
    }

    (contact_forces, contact_strain_energy)
}

/// Evaluates unilateral Augmented-Lagrangian self-contact across split interior crack banks
/// for all bodies with active [`CrackSelfContactStencil`]s (`P5-T57`), subtracting repulsive
/// contact forces from `f_resisting` (sign convention $\mathbf{f}_{\text{res}} = \mathbf{f}_{\text{int}} - \mathbf{f}_{\text{contact}}$)
/// and assembling the symmetric PSD contact tangent scaled by `tangent_scale = 1 + alpha`
/// into `row_entries`.
#[allow(clippy::too_many_arguments)]
fn evaluate_dynamic_crack_self_contacts(
    bodies: &[BodyRuntime],
    u_trial: &[Vec<f64>],
    dof_maps: &[Vec<DynDofMap>],
    assemble_tangent: bool,
    tangent_scale: f64,
    f_resisting: &mut [Vec<f64>],
    row_entries: &mut [Vec<(usize, f64)>],
) -> (Vec<Vec<EvaluatedCrackSelfContact>>, f64) {
    let mut per_body_pts = Vec::with_capacity(bodies.len());
    let mut contact_energy = 0.0_f64;

    for (b, body) in bodies.iter().enumerate() {
        if body.crack_stencils.is_empty() {
            per_body_pts.push(Vec::new());
            continue;
        }
        let def_pos: Vec<[f64; 3]> = body
            .mesh
            .nodes
            .iter()
            .enumerate()
            .map(|(nid, n)| {
                let d0 = 3 * nid;
                [
                    n.position[0] + u_trial[b][d0],
                    n.position[1] + u_trial[b][d0 + 1],
                    n.position[2] + u_trial[b][d0 + 2],
                ]
            })
            .collect();
        let pts = evaluate_crack_self_contact_for_body(
            b,
            &body.crack_stencils,
            &body.crack_pairs,
            &body.mesh,
            &def_pos,
            &u_trial[b],
            &body.u,
            Some(&body.active_elements),
        );

        for cp in &pts {
            if !cp.active {
                continue;
            }
            let st = &body.crack_stencils[cp.stencil_idx];
            let f_c = (cp.normal * cp.t_n + cp.t_t) * cp.area;
            if cp.signed_gap < 0.0 && cp.t_n > 0.0 {
                contact_energy += 0.5 * cp.t_n * (-cp.signed_gap) * cp.area;
            }
            for &(nid, w_node) in &cp.dof_weights {
                if w_node.abs() <= 1e-14 {
                    continue;
                }
                let d0 = 3 * nid;
                f_resisting[b][d0] -= w_node * f_c.x;
                f_resisting[b][d0 + 1] -= w_node * f_c.y;
                f_resisting[b][d0 + 2] -= w_node * f_c.z;
            }
            if assemble_tangent {
                let k_n = (cp.normal * cp.normal.transpose()) * (cp.area * st.eps_n);
                let k_loc = (k_n + cp.k_t_mat * cp.area) * tangent_scale;
                for &(na, wa) in &cp.dof_weights {
                    if wa.abs() <= 1e-14 {
                        continue;
                    }
                    let da0 = 3 * na;
                    for ca in 0..3 {
                        let Some((ra, w_da)) = dof_maps[b][da0 + ca].reduced_and_weight() else {
                            continue;
                        };
                        let row_vec = &mut row_entries[ra];
                        for &(nb_id, wb) in &cp.dof_weights {
                            if wb.abs() <= 1e-14 {
                                continue;
                            }
                            let db0 = 3 * nb_id;
                            for cb in 0..3 {
                                if let Some((rb, w_db)) = dof_maps[b][db0 + cb].reduced_and_weight()
                                {
                                    let val = wa * wb * w_da * w_db * k_loc[(ca, cb)];
                                    if val.abs() > 1e-25 {
                                        row_vec.push((rb, val));
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        per_body_pts.push(pts);
    }

    (per_body_pts, contact_energy)
}

/// Unified reduced DOF system mapping full nodal DOFs to independent free nodal DOFs
/// (`0..n_free_nodal`) and dynamic scalar hub pilot DOFs (`n_free_nodal..n_reduced`) (`P5-T14`).
struct DynamicDofSystem {
    dof_maps: Vec<Vec<DynDofMap>>,
    free_to_body_dof: Vec<(usize, usize)>,
    pilot_to_body_hub: Vec<(usize, usize)>,
    n_free_nodal: usize,
    n_reduced: usize,
}

impl DynamicDofSystem {
    fn build(bodies: &[BodyRuntime], pilot_q: Option<&[f64]>) -> Self {
        let mut dof_maps = Vec::with_capacity(bodies.len());
        let mut free_to_body_dof = Vec::new();
        let mut pilot_to_body_hub = Vec::new();

        // First collect all pilot hubs across bodies
        for (b_idx, body) in bodies.iter().enumerate() {
            for (h_idx, hub) in body.hubs.iter().enumerate() {
                if hub.is_pilot() {
                    pilot_to_body_hub.push((b_idx, h_idx));
                }
            }
        }

        // First pass: mark fixed/hub-controlled DOFs, then assign free nodal indices
        let mut hub_controlled_per_body: Vec<Vec<Option<usize>>> = Vec::with_capacity(bodies.len());
        for (b_idx, body) in bodies.iter().enumerate() {
            let n_dofs = body.mesh.node_count() * 3;
            // Some(usize::MAX) => fixed/prescribed hub; Some(pilot_local_idx) => coupled to pilot
            let mut ctrl = vec![None; n_dofs];
            for (h_idx, hub) in body.hubs.iter().enumerate() {
                let pilot_pos = pilot_to_body_hub
                    .iter()
                    .position(|&(pb, ph)| pb == b_idx && ph == h_idx);
                let marker = pilot_pos.unwrap_or(usize::MAX);
                match hub.kind {
                    ResolvedDynamicHubKind::Prismatic {
                        axis,
                        lock_transverse: false,
                        ..
                    } => {
                        if let Some((comp, _)) = aligned_coordinate_axis(axis) {
                            for &nid in &hub.node_ids {
                                if body.active_nodes.get(nid).copied().unwrap_or(false) {
                                    ctrl[3 * nid + comp] = Some(marker);
                                }
                            }
                        } else {
                            for &nid in &hub.node_ids {
                                if body.active_nodes.get(nid).copied().unwrap_or(false) {
                                    let d0 = 3 * nid;
                                    ctrl[d0] = Some(marker);
                                    ctrl[d0 + 1] = Some(marker);
                                    ctrl[d0 + 2] = Some(marker);
                                }
                            }
                        }
                    }
                    _ => {
                        for &nid in &hub.node_ids {
                            if body.active_nodes.get(nid).copied().unwrap_or(false) {
                                let d0 = 3 * nid;
                                ctrl[d0] = Some(marker);
                                ctrl[d0 + 1] = Some(marker);
                                ctrl[d0 + 2] = Some(marker);
                            }
                        }
                    }
                }
            }

            let n_nodes = body.mesh.node_count();
            let mut map = vec![DynDofMap::Fixed; n_dofs];
            for nid in 0..n_nodes {
                if !body.active_nodes[nid] {
                    continue;
                }
                for axis in 0..3 {
                    let d = 3 * nid + axis;
                    if body.boundary.fixed_dofs.contains_key(&d) || ctrl[d].is_some() {
                        continue;
                    }
                    let f_idx = free_to_body_dof.len();
                    map[d] = DynDofMap::Free(f_idx);
                    free_to_body_dof.push((b_idx, d));
                }
            }
            dof_maps.push(map);
            hub_controlled_per_body.push(ctrl);
        }

        let n_free_nodal = free_to_body_dof.len();
        let n_reduced = n_free_nodal + pilot_to_body_hub.len();

        let mut sys = Self {
            dof_maps,
            free_to_body_dof,
            pilot_to_body_hub,
            n_free_nodal,
            n_reduced,
        };

        // Populate initial pilot tangent weights
        let default_q: Vec<f64> = sys
            .pilot_to_body_hub
            .iter()
            .map(|&(b, h)| bodies[b].hubs[h].q)
            .collect();
        sys.refresh_pilot_weights(bodies, pilot_q.unwrap_or(&default_q));
        let _ = hub_controlled_per_body;
        sys
    }

    /// Updates `DynDofMap::Coupled` tangent weights from the current pilot coordinates `pilot_q`.
    fn refresh_pilot_weights(&mut self, bodies: &[BodyRuntime], pilot_q: &[f64]) {
        for (p_idx, &(b_idx, h_idx)) in self.pilot_to_body_hub.iter().enumerate() {
            let reduced_idx = self.n_free_nodal + p_idx;
            let body = &bodies[b_idx];
            let hub = &body.hubs[h_idx];
            let q = pilot_q.get(p_idx).copied().unwrap_or(hub.q);
            match hub.kind {
                ResolvedDynamicHubKind::Revolute { pivot, axis, .. } => {
                    let p0 = Vector3::from(pivot);
                    let ax = Vector3::from(axis);
                    for &nid in &hub.node_ids {
                        if !body.active_nodes.get(nid).copied().unwrap_or(false) {
                            continue;
                        }
                        let r0 = Vector3::from(body.mesh.nodes[nid].position) - p0;
                        let r_rot = rodrigues_rotate(ax, q, r0);
                        let t_i = ax.cross(&r_rot);
                        let d0 = 3 * nid;
                        self.dof_maps[b_idx][d0] = DynDofMap::Coupled {
                            reduced_idx,
                            weight: t_i.x,
                        };
                        self.dof_maps[b_idx][d0 + 1] = DynDofMap::Coupled {
                            reduced_idx,
                            weight: t_i.y,
                        };
                        self.dof_maps[b_idx][d0 + 2] = DynDofMap::Coupled {
                            reduced_idx,
                            weight: t_i.z,
                        };
                    }
                }
                ResolvedDynamicHubKind::Prismatic {
                    axis,
                    lock_transverse,
                    ..
                } => {
                    if !lock_transverse {
                        if let Some((comp, sign)) = aligned_coordinate_axis(axis) {
                            for &nid in &hub.node_ids {
                                if !body.active_nodes.get(nid).copied().unwrap_or(false) {
                                    continue;
                                }
                                self.dof_maps[b_idx][3 * nid + comp] = DynDofMap::Coupled {
                                    reduced_idx,
                                    weight: sign,
                                };
                            }
                            continue;
                        }
                    }
                    for &nid in &hub.node_ids {
                        if !body.active_nodes.get(nid).copied().unwrap_or(false) {
                            continue;
                        }
                        let d0 = 3 * nid;
                        for (comp, &ax_c) in axis.iter().enumerate() {
                            self.dof_maps[b_idx][d0 + comp] = DynDofMap::Coupled {
                                reduced_idx,
                                weight: ax_c,
                            };
                        }
                    }
                }
                ResolvedDynamicHubKind::Fixed => {}
            }
        }
    }
}

/// Adds scaled CSR matrix entries (`scale * T^T * mat * T`) projected via `dof_map` into `row_entries`.
fn add_csr_to_reduced_rows(
    mat: &CsrMatrix,
    dof_map: &[DynDofMap],
    scale: f64,
    row_entries: &mut [Vec<(usize, f64)>],
) {
    if scale.abs() <= 1e-25 {
        return;
    }
    for row in 0..mat.nrows {
        if let Some((fr, wr)) = dof_map[row].reduced_and_weight() {
            let rv = &mut row_entries[fr];
            let start = mat.row_ptr[row];
            let end = mat.row_ptr[row + 1];
            for idx in start..end {
                let col = mat.col_indices[idx];
                if let Some((fc, wc)) = dof_map[col].reduced_and_weight() {
                    let val = scale * wr * wc * mat.values[idx];
                    if val.abs() > 1e-25 {
                        rv.push((fc, val));
                    }
                }
            }
        }
    }
}

/// Computes the dot product of CSR row `row` with vector `x` without allocating temporary buffers.
#[inline]
fn csr_row_dot(mat: &CsrMatrix, row: usize, x: &[f64]) -> f64 {
    let mut sum = 0.0_f64;
    for idx in mat.row_ptr[row]..mat.row_ptr[row + 1] {
        sum += mat.values[idx] * x[mat.col_indices[idx]];
    }
    sum
}

/// Threshold on peak $\sigma_{vM} / E$ above which Co-Rotated geometric stiffness
/// $\mathbf{K}_{\text{geo}}(\boldsymbol{\sigma})$ is automatically enabled (`P5-T23`).
const AUTO_GEO_STIFFNESS_STRESS_RATIO: f64 = 0.01;

/// Returns the maximum von Mises stress-to-Young's-modulus ratio $\max (\sigma_{vM} / E)$
/// across all active elements and Gauss points (`P5-T23`).
fn max_stress_to_modulus_ratio(
    bodies: &[BodyRuntime],
    gp_states_override: Option<&[Vec<GaussPointState>]>,
) -> f64 {
    let mut max_ratio = 0.0_f64;
    for (b_idx, body) in bodies.iter().enumerate() {
        let e_mod = body.material.youngs_modulus_pa.max(1.0);
        let gp_slice: &[GaussPointState] = match gp_states_override {
            Some(all) => &all[b_idx],
            None => &body.gp_states,
        };
        let n_elems = body.active_elements.len();
        if body.mesh.is_tet10() {
            for e_idx in 0..n_elems {
                if !body.active_elements[e_idx] {
                    continue;
                }
                let base = e_idx * 4;
                for q in 0..4 {
                    if let Some(gp) = gp_slice.get(base + q) {
                        let ratio = von_mises_from_voigt(&nalgebra::Vector6::from(gp.stress)) / e_mod;
                        if ratio > max_ratio {
                            max_ratio = ratio;
                        }
                    }
                }
            }
        } else {
            for e_idx in 0..n_elems {
                if !body.active_elements[e_idx] {
                    continue;
                }
                if let Some(gp) = gp_slice.get(e_idx) {
                    let ratio = von_mises_from_voigt(&nalgebra::Vector6::from(gp.stress)) / e_mod;
                    if ratio > max_ratio {
                        max_ratio = ratio;
                    }
                }
            }
        }
    }
    max_ratio
}

/// Adds the symmetrized geometric stiffness contribution of rotating `Revolute` RBE2 pilot hubs
/// to the reduced Newton tangent matrix (`P5-T23`):
/// 1. Tangent-vector curvature $-\sum_{i \in \mathcal{H}} (\mathbf{e} \times \mathbf{t}_i) \cdot \mathbf{g}_i$
///    from differentiating $\mathbf{t}_i(\theta)$ in the HHT-$\alpha$ pilot residual $R_\theta$.
/// 2. Acceleration/velocity curvature $\partial \mathbf{a}_j / \partial \theta = (c_0 - \dot{\theta}^2)\mathbf{t}_j + (\ddot{\theta} + 2c_1\dot{\theta})\mathbf{t}'_j$
///    and $\partial \mathbf{v}_j / \partial \theta = c_1 \mathbf{t}_j + \dot{\theta}\mathbf{t}'_j$
///    (exact on $(\theta, \theta)$ and symmetrized on consistent-mass off-diagonals).
#[allow(clippy::too_many_arguments)]
fn add_revolute_hub_geometric_stiffness(
    bodies: &[BodyRuntime],
    dof_sys: &DynamicDofSystem,
    q_trial: &[f64],
    q_dot_trial: &[f64],
    q_ddot_trial: &[f64],
    v_trial: &[Vec<f64>],
    a_trial: &[Vec<f64>],
    f_res_bodies: &[Vec<f64>],
    f_ext_next: &[Vec<f64>],
    c_v_prev: &[Vec<f64>],
    alpha: f64,
    c1: f64,
    opts: &HhtOptions,
    row_entries: &mut [Vec<(usize, f64)>],
) {
    if dof_sys.pilot_to_body_hub.is_empty() {
        return;
    }
    let one_plus_alpha = 1.0 + alpha;
    let has_c_m = opts.rayleigh_mass_alpha.abs() > 1e-18;
    let has_c_k = opts.rayleigh_stiffness_beta.abs() > 1e-18;
    let has_rayleigh = has_c_m || has_c_k;

    for (p_idx, &(b_idx, h_idx)) in dof_sys.pilot_to_body_hub.iter().enumerate() {
        let body = &bodies[b_idx];
        let hub = &body.hubs[h_idx];
        let ResolvedDynamicHubKind::Revolute { pivot, axis, .. } = hub.kind else {
            continue;
        };

        let pi = dof_sys.n_free_nodal + p_idx;
        let theta = q_trial[p_idx];
        let omega = q_dot_trial[p_idx];
        let ang_acc = q_ddot_trial[p_idx];
        let p0 = Vector3::from(pivot);
        let ax = Vector3::from(axis);
        let d_map = &dof_sys.dof_maps[b_idx];

        let mut k_geo_diag = 0.0_f64;

        for &nid in &hub.node_ids {
            if !body.active_nodes.get(nid).copied().unwrap_or(false) {
                continue;
            }
            let r0 = Vector3::from(body.mesh.nodes[nid].position) - p0;
            let r_rot = rodrigues_rotate(ax, theta, r0);
            let t_i = ax.cross(&r_rot);
            let t_prime = ax.cross(&t_i);
            let t_prime_arr = [t_prime.x, t_prime.y, t_prime.z];
            let da_prime = t_i * (-(omega * omega)) + t_prime * (ang_acc + 2.0 * c1 * omega);
            let da_prime_arr = [da_prime.x, da_prime.y, da_prime.z];
            let dv_prime_arr = [omega * t_prime.x, omega * t_prime.y, omega * t_prime.z];

            let d0 = 3 * nid;
            for c in 0..3 {
                let d = d0 + c;
                let f_ext_hht =
                    one_plus_alpha * f_ext_next[b_idx][d] - alpha * body.f_ext_prev[d];
                let f_res_hht =
                    one_plus_alpha * f_res_bodies[b_idx][d] - alpha * body.f_int_prev[d];
                let m_a_d = csr_row_dot(&body.mass_matrix, d, &a_trial[b_idx]);
                let f_damp_hht = if has_rayleigh {
                    let mut cv_cur = 0.0_f64;
                    if has_c_m {
                        cv_cur += opts.rayleigh_mass_alpha
                            * csr_row_dot(&body.mass_matrix, d, &v_trial[b_idx]);
                    }
                    if has_c_k {
                        if let Some(ref k0) = body.rayleigh_k0 {
                            cv_cur += opts.rayleigh_stiffness_beta
                                * csr_row_dot(k0, d, &v_trial[b_idx]);
                        }
                    }
                    let cv_p = c_v_prev
                        .get(b_idx)
                        .and_then(|v| v.get(d))
                        .copied()
                        .unwrap_or(0.0);
                    one_plus_alpha * cv_cur - alpha * cv_p
                } else {
                    0.0
                };

                // 1. Force-curvature term: -(dt_i / dtheta) . g_i
                let g_d = f_ext_hht - m_a_d - f_damp_hht - f_res_hht;
                k_geo_diag -= t_prime_arr[c] * g_d;

                // 2. Kinematic curvature of M * (da/dtheta) and (1 + alpha) * C * (dv/dtheta)
                let da_c = da_prime_arr[c];
                let dv_c = dv_prime_arr[c];
                let m_coeff = da_c
                    + if has_c_m {
                        one_plus_alpha * opts.rayleigh_mass_alpha * dv_c
                    } else {
                        0.0
                    };
                if m_coeff.abs() > 1e-25 {
                    let start = body.mass_matrix.row_ptr[d];
                    let end = body.mass_matrix.row_ptr[d + 1];
                    for idx in start..end {
                        let col = body.mass_matrix.col_indices[idx];
                        let m_val = body.mass_matrix.values[idx];
                        match d_map[col] {
                            DynDofMap::Coupled {
                                reduced_idx,
                                weight,
                            } if reduced_idx == pi => {
                                k_geo_diag += weight * m_val * m_coeff;
                            }
                            DynDofMap::Free(fi) => {
                                let sym_val = 0.5 * m_val * m_coeff;
                                if sym_val.abs() > 1e-25 {
                                    row_entries[fi].push((pi, sym_val));
                                    row_entries[pi].push((fi, sym_val));
                                }
                            }
                            _ => {}
                        }
                    }
                }
                if has_c_k && dv_c.abs() > 1e-25 {
                    if let Some(ref k0) = body.rayleigh_k0 {
                        let k0_coeff = one_plus_alpha * opts.rayleigh_stiffness_beta * dv_c;
                        let start = k0.row_ptr[d];
                        let end = k0.row_ptr[d + 1];
                        for idx in start..end {
                            let col = k0.col_indices[idx];
                            let k_val = k0.values[idx];
                            match d_map[col] {
                                DynDofMap::Coupled {
                                    reduced_idx,
                                    weight,
                                } if reduced_idx == pi => {
                                    k_geo_diag += weight * k_val * k0_coeff;
                                }
                                DynDofMap::Free(fi) => {
                                    let sym_val = 0.5 * k_val * k0_coeff;
                                    if sym_val.abs() > 1e-25 {
                                        row_entries[fi].push((pi, sym_val));
                                        row_entries[pi].push((fi, sym_val));
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                }
            }
        }

        if k_geo_diag.abs() > 1e-25 {
            row_entries[pi].push((pi, k_geo_diag));
        }
    }
}

/// Computes per-hub reaction forces, torques, coordinates, and velocities across all bodies (`P5-T14`).
#[allow(clippy::too_many_arguments)]
fn compute_all_hub_reactions(
    bodies: &[BodyRuntime],
    u_cur: &[Vec<f64>],
    v_cur: &[Vec<f64>],
    a_cur: &[Vec<f64>],
    f_res_cur: &[Vec<f64>],
    f_ext_cur: &[Vec<f64>],
    q_coords: &[Vec<(f64, f64)>],
    alpha: f64,
    use_hht_prev: bool,
    c_v_prev: Option<&[Vec<f64>]>,
    opts: &HhtOptions,
) -> Vec<DynamicHubReaction> {
    let mut reactions = Vec::new();
    for (b_idx, body) in bodies.iter().enumerate() {
        if body.hubs.is_empty() {
            continue;
        }
        let nd = body.u.len();
        let mut m_a = vec![0.0; nd];
        body.mass_matrix.spmv(&a_cur[b_idx], &mut m_a);
        let c_v_cur = body.damping_force(&v_cur[b_idx], opts);

        for (h_idx, hub) in body.hubs.iter().enumerate() {
            let (coord, vel) = q_coords[b_idx][h_idx];
            let pivot_vec = match hub.kind {
                ResolvedDynamicHubKind::Revolute { pivot, .. } => Vector3::from(pivot),
                _ => {
                    let mut centroid = Vector3::zeros();
                    let mut cnt = 0usize;
                    for &nid in &hub.node_ids {
                        if body.active_nodes.get(nid).copied().unwrap_or(false) {
                            let p = body.mesh.nodes[nid].position;
                            centroid += Vector3::new(
                                p[0] + u_cur[b_idx][3 * nid],
                                p[1] + u_cur[b_idx][3 * nid + 1],
                                p[2] + u_cur[b_idx][3 * nid + 2],
                            );
                            cnt += 1;
                        }
                    }
                    if cnt > 0 {
                        centroid / (cnt as f64)
                    } else {
                        Vector3::zeros()
                    }
                }
            };

            let mut net_force = Vector3::zeros();
            let mut net_torque = Vector3::zeros();
            let mut active_cnt = 0usize;
            for &nid in &hub.node_ids {
                if !body.active_nodes.get(nid).copied().unwrap_or(false) {
                    continue;
                }
                active_cnt += 1;
                let d0 = 3 * nid;
                let mut f_node = [0.0; 3];
                for (c, fn_c) in f_node.iter_mut().enumerate() {
                    let d = d0 + c;
                    let (f_res_eff, f_ext_eff, f_damp_eff) = if use_hht_prev {
                        let cv_p = c_v_prev
                            .and_then(|v| v.get(b_idx))
                            .and_then(|vb| vb.get(d))
                            .copied()
                            .unwrap_or(0.0);
                        (
                            (1.0 + alpha) * f_res_cur[b_idx][d] - alpha * body.f_int_prev[d],
                            (1.0 + alpha) * f_ext_cur[b_idx][d] - alpha * body.f_ext_prev[d],
                            (1.0 + alpha) * c_v_cur[d] - alpha * cv_p,
                        )
                    } else {
                        (f_res_cur[b_idx][d], f_ext_cur[b_idx][d], c_v_cur[d])
                    };
                    *fn_c = m_a[d] + f_damp_eff + f_res_eff - f_ext_eff;
                }
                let fv = Vector3::from(f_node);
                net_force += fv;
                let p_ref = body.mesh.nodes[nid].position;
                let x_def = Vector3::new(
                    p_ref[0] + u_cur[b_idx][d0],
                    p_ref[1] + u_cur[b_idx][d0 + 1],
                    p_ref[2] + u_cur[b_idx][d0 + 2],
                );
                net_torque += (x_def - pivot_vec).cross(&fv);
            }

            let reaction_effort = match hub.kind {
                ResolvedDynamicHubKind::Revolute { axis, .. } => {
                    net_torque.dot(&Vector3::from(axis))
                }
                ResolvedDynamicHubKind::Prismatic { axis, .. } => {
                    net_force.dot(&Vector3::from(axis))
                }
                ResolvedDynamicHubKind::Fixed => net_force.norm(),
            };

            reactions.push(DynamicHubReaction {
                body_index: b_idx,
                part_id: body.part_id.clone(),
                hub_name: hub.name.clone(),
                kind: hub.kind_str().to_string(),
                node_count: active_cnt,
                coordinate: coord,
                velocity: vel,
                reaction_effort,
                reaction_force_n: [net_force.x, net_force.y, net_force.z],
                reaction_torque_nm: [net_torque.x, net_torque.y, net_torque.z],
            });
        }
    }
    reactions
}

/// Solves $\mathbf{T}^T \mathbf{M} \mathbf{T}\,\ddot{\mathbf{y}}_0 = \mathbf{T}^T(\mathbf{f}_{\text{ext}}(0) - \mathbf{C}\mathbf{v}_0 - \mathbf{f}_{\text{res}}(0) - \mathbf{M}\mathbf{a}_{\text{presc},0}) + \mathbf{Q}_{\text{pilot}}(0)$
/// to obtain dynamically consistent initial nodal and pilot accelerations at $t = 0$.
fn compute_initial_accelerations(
    bodies: &mut [BodyRuntime],
    pairs: &[ContactPairSpec],
    opts: &HhtOptions,
    overlap_state: &InitialContactOverlapState,
) -> Result<(f64, f64, Vec<DynamicContactForce>, Vec<DynamicHubReaction>), FeaError> {
    let dof_sys = DynamicDofSystem::build(bodies, None);
    let mut dummy_rows: Vec<Vec<(usize, f64)>> = Vec::new();

    let mut f_int_bodies = Vec::with_capacity(bodies.len());
    let mut total_we = 0.0_f64;
    let mut total_wp = 0.0_f64;

    for (b, body) in bodies.iter_mut().enumerate() {
        let u0 = body.u.clone();
        let (f_int, gp, rots, we, wp) = evaluate_body_continuum(
            body,
            &u0,
            opts,
            false,
            &dof_sys.dof_maps[b],
            0.0,
            &mut dummy_rows,
        );
        body.gp_states = gp;
        body.gp_rotations = rots;
        body.f_ext_prev = body.external_force_at(0.0);
        f_int_bodies.push(f_int);
        total_we += we;
        total_wp += wp;
    }

    let u_curr: Vec<Vec<f64>> = bodies.iter().map(|b| b.u.clone()).collect();
    let v_curr: Vec<Vec<f64>> = bodies.iter().map(|b| b.v.clone()).collect();
    let (contact_forces, contact_e) = evaluate_dynamic_contacts(
        bodies,
        pairs,
        &u_curr,
        &v_curr,
        opts.dt_initial_s,
        0.0,
        0.0,
        opts,
        Some(overlap_state),
        &dof_sys.dof_maps,
        false,
        0.0,
        &mut f_int_bodies,
        &mut dummy_rows,
        None,
        None,
    );
    total_we += contact_e;

    for (b, body) in bodies.iter_mut().enumerate() {
        body.f_int_prev = f_int_bodies[b].clone();
    }

    // Solve per-body reduced mass system M_red * a_red = rhs (M is block-diagonal by body)
    for (b, body) in bodies.iter_mut().enumerate() {
        let n_dofs = body.mesh.node_count() * 3;
        let mut local_map = vec![DynDofMap::Fixed; n_dofs];
        let mut local_free_list = Vec::new();
        for (d, slot) in local_map.iter_mut().enumerate().take(n_dofs) {
            if matches!(dof_sys.dof_maps[b][d], DynDofMap::Free(_)) {
                *slot = DynDofMap::Free(local_free_list.len());
                local_free_list.push(d);
            }
        }
        let n_loc_free = local_free_list.len();
        let mut local_pilots: Vec<usize> = Vec::new();
        for (h_idx, hub) in body.hubs.iter().enumerate() {
            if hub.is_pilot() {
                let p_red = n_loc_free + local_pilots.len();
                local_pilots.push(h_idx);
                match hub.kind {
                    ResolvedDynamicHubKind::Revolute { pivot, axis, .. } => {
                        let p0 = Vector3::from(pivot);
                        let ax = Vector3::from(axis);
                        for &nid in &hub.node_ids {
                            if !body.active_nodes.get(nid).copied().unwrap_or(false) {
                                continue;
                            }
                            let r0 = Vector3::from(body.mesh.nodes[nid].position) - p0;
                            let r_rot = rodrigues_rotate(ax, hub.q, r0);
                            let t_i = ax.cross(&r_rot);
                            let d0 = 3 * nid;
                            local_map[d0] = DynDofMap::Coupled {
                                reduced_idx: p_red,
                                weight: t_i.x,
                            };
                            local_map[d0 + 1] = DynDofMap::Coupled {
                                reduced_idx: p_red,
                                weight: t_i.y,
                            };
                            local_map[d0 + 2] = DynDofMap::Coupled {
                                reduced_idx: p_red,
                                weight: t_i.z,
                            };
                        }
                    }
                    ResolvedDynamicHubKind::Prismatic {
                        axis,
                        lock_transverse,
                        ..
                    } => {
                        if !lock_transverse {
                            if let Some((comp, sign)) = aligned_coordinate_axis(axis) {
                                for &nid in &hub.node_ids {
                                    if body.active_nodes.get(nid).copied().unwrap_or(false) {
                                        local_map[3 * nid + comp] = DynDofMap::Coupled {
                                            reduced_idx: p_red,
                                            weight: sign,
                                        };
                                    }
                                }
                                continue;
                            }
                        }
                        for &nid in &hub.node_ids {
                            if !body.active_nodes.get(nid).copied().unwrap_or(false) {
                                continue;
                            }
                            let d0 = 3 * nid;
                            for (comp, &ax_c) in axis.iter().enumerate() {
                                local_map[d0 + comp] = DynDofMap::Coupled {
                                    reduced_idx: p_red,
                                    weight: ax_c,
                                };
                            }
                        }
                    }
                    ResolvedDynamicHubKind::Fixed => {}
                }
            }
        }
        let n_loc_red = n_loc_free + local_pilots.len();

        // Preserve any prescribed hub t=0 acceleration (e.g. non-zero centripetal or ramp accel)
        let mut a_presc = vec![0.0; n_dofs];
        for hub in &body.hubs {
            if !hub.is_pilot() {
                let mut u_tmp = body.u.clone();
                let mut v_tmp = body.v.clone();
                hub.apply_kinematics_to_nodes(
                    &body.mesh,
                    &body.active_nodes,
                    hub.q,
                    hub.q_dot,
                    hub.q_ddot,
                    &mut u_tmp,
                    &mut v_tmp,
                    &mut a_presc,
                );
            }
        }

        if n_loc_red == 0 {
            body.a = a_presc;
            continue;
        }

        let mut m_a_presc = vec![0.0; n_dofs];
        body.mass_matrix.spmv(&a_presc, &mut m_a_presc);
        let cv0 = body.damping_force(&body.v, opts);

        let mut rhs = vec![0.0; n_loc_red];
        for d in 0..n_dofs {
            if let Some((ri, w)) = local_map[d].reduced_and_weight() {
                rhs[ri] += w * (body.f_ext_prev[d] - cv0[d] - body.f_int_prev[d] - m_a_presc[d]);
            }
        }
        for (lp_i, &h_idx) in local_pilots.iter().enumerate() {
            let hub = &mut body.hubs[h_idx];
            let (q_eff0, _) =
                hub.eval_pilot_effort_and_tangent(hub.q, hub.q_dot, 0.0, 0.0, opts.dt_initial_s);
            hub.q_effort_prev = q_eff0;
            rhs[n_loc_free + lp_i] += q_eff0;
        }

        let mut m_rows = vec![Vec::with_capacity(24); n_loc_red];
        add_csr_to_reduced_rows(&body.mass_matrix, &local_map, 1.0, &mut m_rows);
        let m_red = CsrMatrix::from_row_entries(n_loc_red, n_loc_red, m_rows);
        let a_red = solve_linear_robust(&m_red, &rhs, opts.linear_solver, opts.linear_solver_options)?;

        body.a = a_presc;
        for (fi, &d) in local_free_list.iter().enumerate() {
            body.a[d] = a_red[fi];
        }
        for (lp_i, &h_idx) in local_pilots.iter().enumerate() {
            body.hubs[h_idx].q_ddot = a_red[n_loc_free + lp_i];
            let (q, qd, qdd) = (
                body.hubs[h_idx].q,
                body.hubs[h_idx].q_dot,
                body.hubs[h_idx].q_ddot,
            );
            let hub_clone = body.hubs[h_idx].clone();
            hub_clone.apply_kinematics_to_nodes(
                &body.mesh,
                &body.active_nodes,
                q,
                qd,
                qdd,
                &mut body.u,
                &mut body.v,
                &mut body.a,
            );
        }
    }

    let u_all: Vec<Vec<f64>> = bodies.iter().map(|b| b.u.clone()).collect();
    let v_all: Vec<Vec<f64>> = bodies.iter().map(|b| b.v.clone()).collect();
    let a_all: Vec<Vec<f64>> = bodies.iter().map(|b| b.a.clone()).collect();
    let f_res_all: Vec<Vec<f64>> = bodies.iter().map(|b| b.f_int_prev.clone()).collect();
    let f_ext_all: Vec<Vec<f64>> = bodies.iter().map(|b| b.f_ext_prev.clone()).collect();
    let q_coords: Vec<Vec<(f64, f64)>> = bodies
        .iter()
        .map(|b| b.hubs.iter().map(|h| (h.q, h.q_dot)).collect())
        .collect();
    let init_hub_reactions = compute_all_hub_reactions(
        bodies,
        &u_all,
        &v_all,
        &a_all,
        &f_res_all,
        &f_ext_all,
        &q_coords,
        opts.clamped_alpha(),
        false,
        None,
        opts,
    );

    Ok((total_we, total_wp, contact_forces, init_hub_reactions))
}

// ============================================================================
// Public HHT-α Implicit Dynamic Solvers
// ============================================================================

/// Runs an implicit `HHT-α` dynamic FEA simulation on a single deformable body
/// with adaptive time stepping, optional $J_2$ plasticity, optional fracture/erosion,
/// progress callback, and cancellation token (`P5-T6`).
pub fn solve_dynamic_hht_single_body<F>(
    body: DynamicBodySpec,
    options: HhtOptions,
    progress_cb: Option<F>,
    cancel_flag: Option<&AtomicBool>,
) -> Result<DynamicHhtReport, FeaError>
where
    F: FnMut(DynamicProgressUpdate),
{
    solve_dynamic_hht_coupled(vec![body], &[], options, progress_cb, cancel_flag)
}

/// Runs a multi-body coupled implicit `HHT-α` dynamic FEA simulation supporting:
/// - Unconditional stability without CFL time-step restriction ($\Delta t \gg \Delta t_{\text{CFL}}$)
/// - Consistent or strictly positive lumped mass matrices (`TET4` & `TET10`)
/// - Parallel `rayon` element tangent/force evaluation + RCM sparse direct $LDL^T$ / `IC(0)-PCG`
/// - Deformable-to-deformable and deformable-to-rigid contact with friction
/// - $J_2$ elastoplasticity + continuum damage / element erosion + connected-component fragment detachment
/// - Adaptive time-step bisection on Newton/contact/plasticity/fracture events with full rollback
/// - Real-time progress callback (for SSE streaming) and `AtomicBool` cancellation.
pub fn solve_dynamic_hht_coupled<F>(
    body_specs: Vec<DynamicBodySpec>,
    pairs: &[ContactPairSpec],
    options: HhtOptions,
    progress_cb: Option<F>,
    cancel_flag: Option<&AtomicBool>,
) -> Result<DynamicHhtReport, FeaError>
where
    F: FnMut(DynamicProgressUpdate),
{
    solve_dynamic_hht_coupled_with_frames(
        body_specs,
        pairs,
        options,
        progress_cb,
        None::<fn(&DynamicFrameSnapshot)>,
        cancel_flag,
    )
}

/// Variant of [`solve_dynamic_hht_coupled`] that invokes `frame_cb` immediately whenever
/// Frame 0 or a newly recorded timeline [`DynamicFrameSnapshot`] finishes computing, enabling
/// live frame-by-frame streaming to UI viewports and incremental caches during long solves.
pub fn solve_dynamic_hht_coupled_with_frames<FP, FF>(
    body_specs: Vec<DynamicBodySpec>,
    pairs: &[ContactPairSpec],
    options: HhtOptions,
    mut progress_cb: Option<FP>,
    mut frame_cb: Option<FF>,
    cancel_flag: Option<&AtomicBool>,
) -> Result<DynamicHhtReport, FeaError>
where
    FP: FnMut(DynamicProgressUpdate),
    FF: FnMut(&DynamicFrameSnapshot),
{
    let start_wall = Instant::now();

    if body_specs.is_empty() {
        return Err(FeaError::EmptyMesh);
    }
    if !options.total_time_s.is_finite() || options.total_time_s <= 0.0 {
        return Err(FeaError::General(format!(
            "Invalid HHT-alpha total_time_s: {} (must be > 0)",
            options.total_time_s
        )));
    }
    if !options.dt_initial_s.is_finite() || options.dt_initial_s <= 0.0 {
        return Err(FeaError::General(format!(
            "Invalid HHT-alpha dt_initial_s: {} (must be > 0)",
            options.dt_initial_s
        )));
    }

    let alpha = options.clamped_alpha();
    let beta = options.beta();
    let gamma = options.gamma();
    let dt_min = options.dt_min_s.max(1e-10).min(options.dt_initial_s);
    let dt_max = options.dt_max_s.max(options.dt_initial_s);

    // 1. Initialize per-body runtime structures and compute worst-case explicit CFL step
    let mut work_pairs: Vec<ContactPairSpec> = pairs.to_vec();
    let mut bodies = Vec::with_capacity(body_specs.len());
    let mut cfl_critical_dt_s = f64::INFINITY;

    for (body_idx, spec) in body_specs.into_iter().enumerate() {
        if spec.density_kg_m3 <= 0.0 || !spec.density_kg_m3.is_finite() {
            return Err(FeaError::General(format!(
                "Invalid density_kg_m3 ({}) for body '{}'",
                spec.density_kg_m3, spec.part_id
            )));
        }
        let body_cfl = estimate_cfl_critical_dt(
            &spec.mesh,
            spec.material.youngs_modulus_pa,
            spec.material.poissons_ratio,
            spec.density_kg_m3,
        );
        cfl_critical_dt_s = cfl_critical_dt_s.min(body_cfl);

        let elements = DynamicElements::from_mesh(&spec.mesh)?;
        let element_volumes = elements.element_volumes();
        let n_nodes = spec.mesh.node_count();
        let n_dofs = n_nodes * 3;
        let n_elems = elements.element_count();
        let n_gps = elements.gp_count();
        let resolved_bc = spec.boundary.resolve_allowing_unconstrained(&spec.mesh)?;

        let mut resolved_hubs = Vec::with_capacity(spec.hub_couplings.len());
        for (h_idx, h_spec) in spec.hub_couplings.iter().enumerate() {
            resolved_hubs.push(ResolvedDynamicHub::from_spec(h_spec, &spec.mesh, h_idx)?);
        }

        let mut anchored_nodes = HashSet::new();
        for &fixed_dof in resolved_bc.fixed_dofs.keys() {
            anchored_nodes.insert(fixed_dof / 3);
        }
        for hub in &resolved_hubs {
            for &nid in &hub.node_ids {
                anchored_nodes.insert(nid);
            }
        }

        let had_user_u0 = spec.initial_displacement.is_some();
        let had_user_v0 = spec.initial_velocity.is_some();

        let mut u0 = match spec.initial_displacement {
            Some(u) if u.len() == n_dofs => u,
            Some(u) => {
                return Err(FeaError::General(format!(
                    "Initial displacement length mismatch for '{}': got {}, expected {}",
                    spec.part_id,
                    u.len(),
                    n_dofs
                )));
            }
            None => vec![0.0; n_dofs],
        };
        // Enforce prescribed Dirichlet values at t = 0
        for (&d, &val) in &resolved_bc.fixed_dofs {
            if d < n_dofs {
                u0[d] = val;
            }
        }

        let mut v0 = match spec.initial_velocity {
            Some(v) if v.len() == n_dofs => v,
            Some(v) => {
                return Err(FeaError::General(format!(
                    "Initial velocity length mismatch for '{}': got {}, expected {}",
                    spec.part_id,
                    v.len(),
                    n_dofs
                )));
            }
            None => vec![0.0; n_dofs],
        };
        for &d in resolved_bc.fixed_dofs.keys() {
            if d < n_dofs {
                v0[d] = 0.0;
            }
        }

        let active_elements = vec![true; n_elems];
        let active_nodes = vec![true; n_nodes];

        // If a body has a single instant-start PrescribedVelocity hub and no manual initial
        // velocity, initialize the whole body with the kinematically consistent rigid velocity
        // (and initial angle/offset if q0 != 0) to avoid artificial elastic startup shock.
        if resolved_hubs.len() == 1 && !had_user_v0 && resolved_bc.fixed_dofs.is_empty() {
            let hub = &resolved_hubs[0];
            match hub.kind {
                ResolvedDynamicHubKind::Revolute {
                    pivot,
                    axis,
                    drive:
                        DynamicRevoluteDrive::PrescribedVelocity {
                            ramp_duration_s, ..
                        },
                } if ramp_duration_s <= 1e-12 => {
                    let p0 = Vector3::from(pivot);
                    let ax = Vector3::from(axis);
                    for i in 0..n_nodes {
                        let r0 = Vector3::from(spec.mesh.nodes[i].position) - p0;
                        let r_rot = rodrigues_rotate(ax, hub.q, r0);
                        if !had_user_u0 && hub.q.abs() > 1e-15 {
                            let ui = r_rot - r0;
                            u0[3 * i] = ui.x;
                            u0[3 * i + 1] = ui.y;
                            u0[3 * i + 2] = ui.z;
                        }
                        let vi = ax.cross(&r_rot) * hub.q_dot;
                        v0[3 * i] = vi.x;
                        v0[3 * i + 1] = vi.y;
                        v0[3 * i + 2] = vi.z;
                    }
                }
                ResolvedDynamicHubKind::Prismatic {
                    axis,
                    drive:
                        DynamicPrismaticDrive::PrescribedVelocity {
                            ramp_duration_s, ..
                        },
                    ..
                } if ramp_duration_s <= 1e-12 => {
                    for i in 0..n_nodes {
                        for c in 0..3 {
                            if !had_user_u0 && hub.q.abs() > 1e-15 {
                                u0[3 * i + c] = axis[c] * hub.q;
                            }
                            v0[3 * i + c] = axis[c] * hub.q_dot;
                        }
                    }
                }
                _ => {}
            }
        }

        let mut a0_init = vec![0.0; n_dofs];
        for hub in &resolved_hubs {
            hub.apply_kinematics_to_nodes(
                &spec.mesh,
                &active_nodes,
                hub.q,
                hub.q_dot,
                hub.q_ddot,
                &mut u0,
                &mut v0,
                &mut a0_init,
            );
        }

        let mut surface = DeformedSurfaceMesh::from_tetra_mesh(&spec.mesh);
        if !pairs.is_empty() {
            surface.update_from_displacements(&spec.mesh, &u0);
        }

        let eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

        // Assemble K0 if stiffness-proportional Rayleigh damping is requested
        let rayleigh_k0 = if options.rayleigh_stiffness_beta.abs() > 1e-18 {
            let d_mat = crate::elasticity::isotropic_elasticity_matrix(
                spec.material.youngs_modulus_pa,
                spec.material.poissons_ratio,
            )?;
            let mut k_rows: Vec<Vec<(usize, f64)>> = vec![Vec::with_capacity(48); n_dofs];
            match &elements {
                DynamicElements::Tet4(es) => {
                    for e in es {
                        let ke = e.stiffness_matrix(&d_mat);
                        let mut dofs = [0usize; 12];
                        for (li, &nid) in e.node_indices.iter().enumerate() {
                            dofs[3 * li] = 3 * nid;
                            dofs[3 * li + 1] = 3 * nid + 1;
                            dofs[3 * li + 2] = 3 * nid + 2;
                        }
                        for a in 0..12 {
                            for b in 0..12 {
                                let v = ke[(a, b)];
                                if v.abs() > 1e-25 {
                                    k_rows[dofs[a]].push((dofs[b], v));
                                }
                            }
                        }
                    }
                }
                DynamicElements::Tet10(es) => {
                    for e in es {
                        let ke = e.stiffness_matrix(&d_mat);
                        let mut dofs = [0usize; 30];
                        for (li, &nid) in e.node_indices.iter().enumerate() {
                            dofs[3 * li] = 3 * nid;
                            dofs[3 * li + 1] = 3 * nid + 1;
                            dofs[3 * li + 2] = 3 * nid + 2;
                        }
                        for a in 0..30 {
                            for b in 0..30 {
                                let v = ke[(a, b)];
                                if v.abs() > 1e-25 {
                                    k_rows[dofs[a]].push((dofs[b], v));
                                }
                            }
                        }
                    }
                }
            }
            Some(CsrMatrix::from_row_entries(n_dofs, n_dofs, k_rows))
        } else {
            None
        };

        let effective_mat = if spec.damage_params.is_some_and(|p| {
            p.failure_mode == mcp_cad_core::material::FailureMode::Brittle
        }) {
            spec.material.purely_elastic()
        } else {
            spec.material
        };
        let mut rt = BodyRuntime {
            body_idx,
            part_id: spec.part_id,
            mesh: spec.mesh,
            elements,
            element_volumes,
            material: effective_mat,
            density_kg_m3: spec.density_kg_m3,
            boundary: resolved_bc,
            hubs: resolved_hubs,
            gravity: spec.gravity,
            force_curve: spec.force_curve,
            damage_params: spec.damage_params,
            fracture_topology_mode: options.fracture_topology_mode,
            anchored_nodes,
            surface,
            mass_matrix: CsrMatrix::from_row_entries(n_dofs, n_dofs, vec![Vec::new(); n_dofs]),
            rayleigh_k0,
            gravity_force: vec![0.0; n_dofs],
            u: u0,
            v: v0,
            a: a0_init,
            f_int_prev: vec![0.0; n_dofs],
            f_ext_prev: vec![0.0; n_dofs],
            gp_states: vec![GaussPointState::default(); n_gps],
            gp_rotations: vec![eye; n_gps],
            damage_states: vec![ElementDamageState::default(); n_elems],
            active_elements,
            active_nodes,
            eroded_elements: Vec::new(),
            split_faces: HashSet::new(),
            crack_pairs: Vec::new(),
            crack_stencils: Vec::new(),
            last_crack_self_penetration_m: 0.0,
            last_crack_self_contact_force_n: 0.0,
            plastic_yield_logged: false,
            crack_init_logged: false,
            cumulative_fracture_energy_j: 0.0,
            next_fragment_counter: 0,
        };
        rt.recompute_active_nodes();
        rt.rebuild_mass_and_gravity(options.mass_matrix_kind);
        rt.update_hub_inertia_estimates();
        bodies.push(rt);
    }

    if !cfl_critical_dt_s.is_finite() {
        cfl_critical_dt_s = 1e-6;
    }

    // 2. Detect initial geometric contact overlaps at t = 0 and compute consistent a_0 (`P5-T23`)
    let mut overlap_state = detect_initial_contact_overlaps(&bodies, &work_pairs, &options);
    let (init_we, init_wp, init_contacts, init_hub_reactions) =
        compute_initial_accelerations(&mut bodies, &work_pairs, &options, &overlap_state)?;
    let init_ke: f64 = bodies.iter().map(BodyRuntime::kinetic_energy).sum();
    let initial_mech_energy = init_ke + init_we;

    let mut frames: Vec<DynamicFrameSnapshot> = Vec::new();
    let mut events: Vec<DynamicTimelineEvent> = Vec::new();
    let mut all_detached_fragments: Vec<DetachedFragment> = Vec::new();
    let mut conservation_checks: Vec<ConservationCheck> = Vec::new();
    let mut max_crack_self_pen_overall = 0.0_f64;
    let mut cumulative_ext_work = 0.0_f64;

    if overlap_state.overlapping_node_count > 0 {
        events.push(DynamicTimelineEvent {
            time_s: 0.0,
            kind: "initial_contact_overlap".to_string(),
            part_id: None,
            description: format!(
                "Initial contact overlap detected at t=0 ({} slave node(s), max penetration = {:.4} mm); policy = {:?}",
                overlap_state.overlapping_node_count,
                overlap_state.max_initial_penetration_m * 1e3,
                overlap_state.mode
            ),
        });
    }

    // Frame 0 (initial state at t = 0)
    frames.push(DynamicFrameSnapshot {
        frame_index: 0,
        time_s: 0.0,
        dt_used_s: 0.0,
        newton_iterations: 0,
        bodies: bodies.iter().map(BodyRuntime::build_frame_snapshot).collect(),
        contact_forces: init_contacts,
        detached_fragments: Vec::new(),
        energy: DynamicEnergyBalance {
            kinetic_j: init_ke,
            elastic_j: init_we,
            plastic_j: init_wp,
            fracture_j: 0.0,
            external_work_j: 0.0,
            total_mechanical_j: initial_mech_energy,
            total_energy_j: initial_mech_energy + init_wp,
        },
        hub_reactions: init_hub_reactions,
    });

    if let Some(cb_f) = frame_cb.as_mut() {
        cb_f(&frames[0]);
    }

    if let Some(cb) = progress_cb.as_mut() {
        let peak_vm = frames[0]
            .bodies
            .iter()
            .map(|b| b.max_von_mises_pa)
            .fold(0.0_f64, f64::max);
        cb(DynamicProgressUpdate {
            time_s: 0.0,
            total_time_s: options.total_time_s,
            progress_pct: 0.0,
            step_count: 0,
            frame_count: 1,
            current_dt_s: options.dt_initial_s,
            bisections: 0,
            eroded_elements: 0,
            detached_fragments: 0,
            max_von_mises_pa: peak_vm,
        });
    }

    // 3. Adaptive HHT-α time-marching loop
    let mut t_curr = 0.0_f64;
    let mut dt = options.dt_initial_s.clamp(dt_min, dt_max);
    let mut total_steps = 0usize;
    let mut total_newton_iterations = 0usize;
    let mut total_bisections = 0usize;
    let mut min_dt_used = f64::INFINITY;
    let mut max_dt_used = 0.0_f64;
    let mut max_energy_drift_pct = 0.0_f64;
    let mut last_frame_time = 0.0_f64;
    let mut cancelled = false;
    let mut prev_had_contact = false;
    let max_frames = options.max_frames.max(2);
    let mut linear_cache = SparseSolverCache::default();
    let mut cached_single_csr: Option<CachedSingleBodyTangentCsr> = None;
    let mut cached_single_dof_sys: Option<((usize, usize), DynamicDofSystem)> = None;
    let mut single_force_ws: Vec<SingleBodyForceWorkspace> =
        (0..bodies.len()).map(|_| SingleBodyForceWorkspace::new()).collect();
    let mut sticky_geo_stiffness = options.include_geometric_stiffness;
    let mut res_ws = ResidualWorkspace::default();
    let mut ls_res_ws = ResidualWorkspace::default();
    let mut ls_prev = SavedLsState::default();
    let mut ls_cand = SavedLsState::default();
    let mut last_ldlt_active_elems = 0usize;
    let mut clean_step_streak = 0usize;
    let mut prev_step_ls_count = 0usize;

    let mut step_checkpoints: Vec<BodyCheckpoint> = bodies.iter().map(BodyRuntime::checkpoint).collect();
    let has_rayleigh_any = options.rayleigh_mass_alpha.abs() > 1e-18
        || options.rayleigh_stiffness_beta.abs() > 1e-18;

    let end_tol = (options.dt_min_s * 0.25).max(options.total_time_s * 1e-12);
    while t_curr < options.total_time_s - end_tol {
        if cancel_flag.is_some_and(|flag| flag.load(Ordering::Relaxed)) {
            cancelled = true;
            events.push(DynamicTimelineEvent {
                time_s: t_curr,
                kind: "cancelled".to_string(),
                part_id: None,
                description: format!(
                    "Simulation cancelled at t = {:.6} s after {} steps",
                    t_curr, total_steps
                ),
            });
            break;
        }

        let remaining = options.total_time_s - t_curr;
        // Absorb microscopic trailing slivers so we never solve an ill-conditioned 1e-13 s tail step
        let mut step_dt = if remaining <= dt * 1.15 && remaining <= options.dt_max_s {
            remaining
        } else {
            dt.min(remaining)
        };
        for (b, body) in bodies.iter().enumerate() {
            body.checkpoint_into(&mut step_checkpoints[b]);
        }
        let checkpoints = &step_checkpoints;
        let mut step_accepted = false;
        let mut step_bisections = 0usize;

        while !step_accepted {
            let t_next = t_curr + step_dt;
            let c0 = 1.0 / (beta * step_dt * step_dt);
            let c1 = gamma / (beta * step_dt);

            let any_crack_stencils = bodies.iter().any(|b| !b.crack_stencils.is_empty());
            let single_no_pilot = bodies.len() == 1
                && work_pairs.is_empty()
                && !any_crack_stencils
                && bodies[0].hubs.iter().all(|h| !h.is_pilot());
            let curr_active_elems_step: usize = bodies
                .iter()
                .map(|b| b.active_elements.iter().filter(|&&a| a).count())
                .sum();
            let curr_node_count_step = if single_no_pilot {
                bodies[0].mesh.node_count()
            } else {
                0
            };
            let mut owned_dof_sys;
            let dof_sys: &mut DynamicDofSystem = if single_no_pilot {
                let key = (curr_active_elems_step, curr_node_count_step);
                let cache_ok = cached_single_dof_sys
                    .as_ref()
                    .is_some_and(|(k, _)| *k == key);
                if !cache_ok {
                    cached_single_dof_sys = Some((key, DynamicDofSystem::build(&bodies, None)));
                }
                &mut cached_single_dof_sys.as_mut().expect("cached dof_sys").1
            } else {
                owned_dof_sys = DynamicDofSystem::build(&bodies, None);
                &mut owned_dof_sys
            };
            let n_free_nodal = dof_sys.n_free_nodal;
            let n_pilots = dof_sys.pilot_to_body_hub.len();
            let n_red = dof_sys.n_reduced;

            // Precompute Newmark predictors for pilot DOFs
            let mut q_tilde = Vec::with_capacity(n_pilots);
            let mut q_dot_tilde = Vec::with_capacity(n_pilots);
            let mut q_trial = Vec::with_capacity(n_pilots);
            let mut q_dot_trial = Vec::with_capacity(n_pilots);
            let mut q_ddot_trial = Vec::with_capacity(n_pilots);
            for &(b_idx, h_idx) in &dof_sys.pilot_to_body_hub {
                let hub = &bodies[b_idx].hubs[h_idx];
                let qt = hub.q
                    + step_dt * hub.q_dot
                    + 0.5 * step_dt * step_dt * (1.0 - 2.0 * beta) * hub.q_ddot;
                let qdt = hub.q_dot + step_dt * (1.0 - gamma) * hub.q_ddot;
                q_tilde.push(qt);
                q_dot_tilde.push(qdt);
                q_trial.push(qt);
                q_dot_trial.push(qdt);
                q_ddot_trial.push(0.0);
            }
            dof_sys.refresh_pilot_weights(&bodies, &q_trial);

            // Evaluate prescribed (non-pilot) hubs at t_next
            let mut prescribed_next: Vec<Vec<(f64, f64, f64)>> = Vec::with_capacity(bodies.len());
            for body in &bodies {
                let mut ph = Vec::with_capacity(body.hubs.len());
                for hub in &body.hubs {
                    if hub.is_pilot() {
                        ph.push((0.0, 0.0, 0.0));
                    } else {
                        ph.push(hub.prescribed_kinematics_at(t_next));
                    }
                }
                prescribed_next.push(ph);
            }

            // Precompute Newmark predictors u_tilde, v_tilde and external/damping terms at t_n, t_{n+1}
            let mut u_tilde = Vec::with_capacity(bodies.len());
            let mut v_tilde = Vec::with_capacity(bodies.len());
            let mut u_trial = Vec::with_capacity(bodies.len());
            let mut v_trial = Vec::with_capacity(bodies.len());
            let mut a_trial = Vec::with_capacity(bodies.len());
            let mut f_ext_next = Vec::with_capacity(bodies.len());
            let mut c_v_prev = Vec::with_capacity(bodies.len());

            for (b_idx, body) in bodies.iter().enumerate() {
                let nd = body.u.len();
                let mut ut = vec![0.0; nd];
                let mut vt = vec![0.0; nd];
                let mut u_tr = vec![0.0; nd];
                let mut v_tr = vec![0.0; nd];
                let mut a_tr = vec![0.0; nd];
                let bbox_dims = body.mesh.bounding_box().dimensions();
                let bbox_diag = (bbox_dims[0] * bbox_dims[0]
                    + bbox_dims[1] * bbox_dims[1]
                    + bbox_dims[2] * bbox_dims[2])
                    .sqrt()
                    .max(1e-4);
                let safe_pred_disp = (0.01 * bbox_diag).min(5e-3);
                let safe_accel_disp = 2e-4_f64;
                let mut use_quadratic_pred = step_bisections == 0 && total_steps > 0;
                if use_quadratic_pred {
                    for d in 0..nd {
                        if !body.boundary.fixed_dofs.contains_key(&d) {
                            let accel_disp = 0.5 * step_dt * step_dt * body.a[d];
                            let du_pred = step_dt * body.v[d] + accel_disp;
                            if !du_pred.is_finite()
                                || accel_disp.abs() > safe_accel_disp
                                || du_pred.abs() > safe_pred_disp
                            {
                                use_quadratic_pred = false;
                                break;
                            }
                        }
                    }
                }
                for d in 0..nd {
                    if body.boundary.fixed_dofs.contains_key(&d) {
                        let fixed_val = body.boundary.fixed_dofs[&d];
                        ut[d] = fixed_val;
                        vt[d] = 0.0;
                        u_tr[d] = fixed_val;
                        v_tr[d] = 0.0;
                        a_tr[d] = 0.0;
                    } else {
                        ut[d] = body.u[d]
                            + step_dt * body.v[d]
                            + 0.5 * step_dt * step_dt * (1.0 - 2.0 * beta) * body.a[d];
                        vt[d] = body.v[d] + step_dt * (1.0 - gamma) * body.a[d];
                        if use_quadratic_pred {
                            u_tr[d] = ut[d] + beta * step_dt * step_dt * body.a[d];
                            v_tr[d] = vt[d] + gamma * step_dt * body.a[d];
                            a_tr[d] = body.a[d];
                        } else {
                            // Start Newton from the converged previous configuration u_n (never an
                            // uninverted explicit predictor when a_n has impulsive step loads), with
                            // consistent Newmark trial kinematics a_tr = c0 * (u_n - u_tilde).
                            u_tr[d] = body.u[d];
                            v_tr[d] = vt[d] + c1 * (body.u[d] - ut[d]);
                            a_tr[d] = c0 * (body.u[d] - ut[d]);
                        }
                    }
                }
                // Apply prescribed (non-pilot) hubs at t_next
                for (h_idx, hub) in body.hubs.iter().enumerate() {
                    if !hub.is_pilot() {
                        let (qp, qdp, qddp) = prescribed_next[b_idx][h_idx];
                        hub.apply_kinematics_to_nodes(
                            &body.mesh,
                            &body.active_nodes,
                            qp,
                            qdp,
                            qddp,
                            &mut u_tr,
                            &mut v_tr,
                            &mut a_tr,
                        );
                    }
                }
                u_tilde.push(ut);
                v_tilde.push(vt);
                u_trial.push(u_tr);
                v_trial.push(v_tr);
                a_trial.push(a_tr);
                f_ext_next.push(body.external_force_at(t_next));
                if has_rayleigh_any {
                    c_v_prev.push(body.damping_force(&body.v, &options));
                } else {
                    c_v_prev.push(Vec::new());
                }
            }
            // Apply pilot predictors onto coupled hub nodes
            for (p_idx, &(b_idx, h_idx)) in dof_sys.pilot_to_body_hub.iter().enumerate() {
                bodies[b_idx].hubs[h_idx].apply_kinematics_to_nodes(
                    &bodies[b_idx].mesh,
                    &bodies[b_idx].active_nodes,
                    q_trial[p_idx],
                    q_dot_trial[p_idx],
                    q_ddot_trial[p_idx],
                    &mut u_trial[b_idx],
                    &mut v_trial[b_idx],
                    &mut a_trial[b_idx],
                );
            }

            // Newton-Raphson iterations for HHT-α dynamic equilibrium
            let mut converged = n_red == 0;
            let mut iters_used = 0usize;
            let mut last_rel_res = f64::NAN;
            let mut final_f_res: Vec<Vec<f64>> = if n_red == 0 {
                bodies.iter().map(|b| b.f_int_prev.clone()).collect()
            } else {
                Vec::new()
            };
            let mut final_gp: Vec<Vec<GaussPointState>> = if n_red == 0 {
                bodies.iter().map(|b| b.gp_states.clone()).collect()
            } else {
                Vec::new()
            };
            let mut final_rots: Vec<Vec<[[f64; 3]; 3]>> = if n_red == 0 {
                bodies.iter().map(|b| b.gp_rotations.clone()).collect()
            } else {
                Vec::new()
            };
            let mut final_contacts: Vec<DynamicContactForce> = Vec::new();
            let mut final_crack_pts: Vec<Vec<EvaluatedCrackSelfContact>> =
                vec![Vec::new(); bodies.len()];
            let mut final_crack_pen_per_body = vec![0.0_f64; bodies.len()];
            let mut final_crack_force_per_body = vec![0.0_f64; bodies.len()];
            let mut crack_pen_converged = true;
            let mut final_we = 0.0_f64;
            let mut final_wp = 0.0_f64;
            let mut final_pilot_efforts = vec![0.0_f64; n_pilots];

            let mut step_factors_used = 0usize;
            let mut step_ls_triggers = 0usize;

            if n_red > 0 {
                let mut step_opts = options;
                if sticky_geo_stiffness
                    || (options.corotated
                        && !step_opts.include_geometric_stiffness
                        && (step_bisections >= 1
                            || max_stress_to_modulus_ratio(&bodies, None)
                                >= AUTO_GEO_STIFFNESS_STRESS_RATIO))
                {
                    step_opts.include_geometric_stiffness = true;
                }
                let use_single_fast = bodies.len() == 1
                    && work_pairs.is_empty()
                    && n_pilots == 0
                    && !any_crack_stencils;
                let curr_active_elems = curr_active_elems_step;
                let can_reuse_prev_step_ldlt = use_single_fast
                    && step_bisections == 0
                    && prev_step_ls_count == 0
                    && step_opts.include_geometric_stiffness == options.include_geometric_stiffness
                    && linear_cache.last_ldlt.as_ref().is_some_and(|f| f.dimension() == n_red)
                    && linear_cache.last_ldlt_age >= 1
                    && linear_cache.last_ldlt_age <= 8
                    && last_ldlt_active_elems == curr_active_elems
                    && linear_cache.last_ldlt_dt > 0.0
                    && (linear_cache.last_ldlt_dt - step_dt).abs() <= 1e-12 * step_dt;

                let max_crack_al_iters = if any_crack_stencils { 16usize } else { 1usize };
                let mut prev_crack_al_pen = f64::INFINITY;
                let mut prev_crack_rel_lam = f64::INFINITY;
                // Last Augmented Lagrangian iterate whose Newton solve converged with crack-bank
                // self-penetration within `crack_max_penetration_tol` (`P5-T123`). Used as a
                // fallback when a later Uzawa multiplier update drives Newton into active-set
                // chattering (non-convergent cycling across contact switches), instead of
                // rejecting an already admissible time step with `NewtonConvergenceFailed`.
                #[allow(clippy::type_complexity)]
                let mut al_admissible_snapshot: Option<(
                    Vec<Vec<f64>>,
                    Vec<Vec<f64>>,
                    Vec<Vec<f64>>,
                    Vec<f64>,
                    Vec<f64>,
                    Vec<f64>,
                )> = None;

                for al_iter in 0..max_crack_al_iters {
                    converged = false;
                    let mut frozen_contacts: Option<Vec<FrozenDeformableContact>> = None;
                    let mut cached_ldlt_reuse_count = 0usize;
                    let mut aa = AndersonAccelerator::new(5);
                    let mut last_applied_du: Option<Vec<f64>> = None;
                    let mut ls_triggered_prev_iter = false;
                    let mut consecutive_ls = 0usize;
                    let mut r0_step_norm = f64::INFINITY;
                    let mut prev_r_norm = f64::INFINITY;
                    ls_prev.valid = false;

                    for iter in 0..options.max_newton_iterations {
                        iters_used += 1;
                        dof_sys.refresh_pilot_weights(&bodies, &q_trial);

                        let mut row_entries: Vec<Vec<(usize, f64)>> = Vec::new();
                        let mut tangent_assembled = false;
                        let mut f_res_bodies = Vec::with_capacity(bodies.len());
                        let mut trial_gp_bodies = Vec::with_capacity(bodies.len());
                        let mut trial_rot_bodies = Vec::with_capacity(bodies.len());
                        let mut iter_we = 0.0_f64;
                        let mut iter_wp = 0.0_f64;

                        let eval_forces_only =
                            iter >= 1 || (al_iter == 0 && can_reuse_prev_step_ldlt);
                        let m_scale = c0 + (1.0 + alpha) * c1 * options.rayleigh_mass_alpha;
                        let ck_scale = if options.rayleigh_stiffness_beta.abs() > 1e-18 {
                            (1.0 + alpha) * c1 * options.rayleigh_stiffness_beta
                        } else {
                            0.0
                        };
                    let mut prebuilt_k_eff: Option<CsrMatrix> = None;

                    if !eval_forces_only {
                        tangent_assembled = true;
                        let fast_hit = use_single_fast
                            && cached_single_csr.as_ref().is_some_and(|c| {
                                c.n_red == n_red && c.active_elements == bodies[0].active_elements
                            });
                        if fast_hit {
                            let cached = cached_single_csr.as_mut().expect("fast_hit verified");
                            let (forces_opt, k_mat) = cached.assemble(
                                &bodies[0],
                                &u_trial[0],
                                &step_opts,
                                1.0 + alpha,
                                m_scale,
                                ck_scale,
                                true,
                            );
                            let (f_int, gp, rots, we, wp) = forces_opt.expect("forces collected");
                            f_res_bodies.push(f_int);
                            trial_gp_bodies.push(gp);
                            trial_rot_bodies.push(rots);
                            iter_we += we;
                            iter_wp += wp;
                            prebuilt_k_eff = Some(k_mat);
                        } else {
                            row_entries = vec![Vec::with_capacity(96); n_red];
                            // Assemble continuum internal forces & (1 + alpha) * T^T K_T T, plus mass/Rayleigh terms
                            for (b, body) in bodies.iter().enumerate() {
                                let (f_int, gp, rots, we, wp) = evaluate_body_continuum(
                                    body,
                                    &u_trial[b],
                                    &step_opts,
                                    true,
                                    &dof_sys.dof_maps[b],
                                    1.0 + alpha,
                                    &mut row_entries,
                                );
                                f_res_bodies.push(f_int);
                                trial_gp_bodies.push(gp);
                                trial_rot_bodies.push(rots);
                                iter_we += we;
                                iter_wp += wp;

                                add_csr_to_reduced_rows(
                                    &body.mass_matrix,
                                    &dof_sys.dof_maps[b],
                                    m_scale,
                                    &mut row_entries,
                                );
                                if ck_scale.abs() > 0.0 {
                                    if let Some(ref k0) = body.rayleigh_k0 {
                                        add_csr_to_reduced_rows(
                                            k0,
                                            &dof_sys.dof_maps[b],
                                            ck_scale,
                                            &mut row_entries,
                                        );
                                    }
                                }
                            }
                        }
                    } else {
                        for (b, body) in bodies.iter().enumerate() {
                            let (f_int, gp, rots, we, wp) = evaluate_body_continuum_forces_ws(
                                body,
                                &u_trial[b],
                                &step_opts,
                                &mut single_force_ws[b],
                            );
                            f_res_bodies.push(f_int);
                            trial_gp_bodies.push(gp);
                            trial_rot_bodies.push(rots);
                            iter_we += we;
                            iter_wp += wp;
                        }
                    }

                    // Contact forces & symmetric PSD tangent.
                    // After 4 full BVH iterations without convergence on faceted contact meshes,
                    // freeze the master-facet pairing for the remaining polishing iterations of this step.
                    let (mut contacts, contact_e) = evaluate_dynamic_contacts(
                        &bodies,
                        &work_pairs,
                        &u_trial,
                        &v_trial,
                        step_dt,
                        c1,
                        t_next,
                        &step_opts,
                        Some(&overlap_state),
                        &dof_sys.dof_maps,
                        tangent_assembled,
                        if tangent_assembled { 1.0 + alpha } else { 0.0 },
                        &mut f_res_bodies,
                        &mut row_entries,
                        frozen_contacts.as_deref(),
                        None,
                    );
                    iter_we += contact_e;

                    let (mut iter_crack_pts, crack_contact_e) = if any_crack_stencils {
                        evaluate_dynamic_crack_self_contacts(
                            &bodies,
                            &u_trial,
                            &dof_sys.dof_maps,
                            tangent_assembled,
                            if tangent_assembled { 1.0 + alpha } else { 0.0 },
                            &mut f_res_bodies,
                            &mut row_entries,
                        )
                    } else {
                        (Vec::new(), 0.0)
                    };
                    iter_we += crack_contact_e;

                    // Pilot actuation / motor / damping / spring / limit contributions
                    let mut pilot_efforts = vec![0.0_f64; n_pilots];
                    for (p_idx, &(b_idx, h_idx)) in dof_sys.pilot_to_body_hub.iter().enumerate() {
                        let hub = &bodies[b_idx].hubs[h_idx];
                        let (q_eff, k_pilot) = hub.eval_pilot_effort_and_tangent(
                            q_trial[p_idx],
                            q_dot_trial[p_idx],
                            t_next,
                            c1,
                            step_dt,
                        );
                        pilot_efforts[p_idx] = q_eff;
                        if tangent_assembled {
                            let pi = n_free_nodal + p_idx;
                            let k_scaled = (1.0 + alpha) * k_pilot;
                            if k_scaled.abs() > 1e-25 {
                                row_entries[pi].push((pi, k_scaled));
                            }
                        }
                    }
                    if tangent_assembled && prebuilt_k_eff.is_none() {
                        add_revolute_hub_geometric_stiffness(
                            &bodies,
                            dof_sys,
                            &q_trial,
                            &q_dot_trial,
                            &q_ddot_trial,
                            &v_trial,
                            &a_trial,
                            &f_res_bodies,
                            &f_ext_next,
                            &c_v_prev,
                            alpha,
                            c1,
                            &step_opts,
                            &mut row_entries,
                        );
                    }

                    // Compute HHT-α dynamic residual R on reduced DOFs (free nodal + pilots)
                    let (mut r_norm, _f_ref, mut rel_res) = compute_hht_residual_into(
                        &bodies,
                        dof_sys,
                        &v_trial,
                        &a_trial,
                        &f_res_bodies,
                        &f_ext_next,
                        &c_v_prev,
                        &pilot_efforts,
                        alpha,
                        &options,
                        &mut res_ws,
                    );

                    if iter == 0 {
                        r0_step_norm = r_norm;
                    }

                    // Lazy backtracking line search: allow iter == 1 to step onto the rotated/hardened
                    // tangent plane, and allow minor non-monotonicity during Anderson Acceleration
                    // once the residual is well below the initial step residual.
                    let ls_growth_limit = if aa.is_active()
                        && r0_step_norm.is_finite()
                        && r_norm < 0.25 * r0_step_norm
                    {
                        2.5 * prev_r_norm
                    } else if aa.is_active() {
                        1.15 * prev_r_norm
                    } else {
                        0.98 * prev_r_norm
                    };
                    let trigger_ls = eval_forces_only
                        && options.enable_line_search
                        && prev_r_norm.is_finite()
                        && (!r_norm.is_finite()
                            || (iter >= 2 && r_norm > ls_growth_limit)
                            || (iter == 1 && r_norm > 1e4 * prev_r_norm.max(1.0)));
                    if trigger_ls {
                        if ls_prev.valid {
                            let mut best_rc = if r_norm.is_finite() {
                                r_norm
                            } else {
                                f64::INFINITY
                            };
                            let mut s = 0.5_f64;
                            let max_ls_halvings = if any_crack_stencils { 8 } else { 5 };
                            for _ls in 0..max_ls_halvings {
                                ls_cand.copy_trials_from(&ls_prev);

                                for (fi, &(b, d)) in dof_sys.free_to_body_dof.iter().enumerate() {
                                    ls_cand.u[b][d] += s * ls_prev.dy_red[fi];
                                    ls_cand.a[b][d] = c0 * (ls_cand.u[b][d] - u_tilde[b][d]);
                                    ls_cand.v[b][d] =
                                        v_tilde[b][d] + c1 * (ls_cand.u[b][d] - u_tilde[b][d]);
                                }
                                for (p_idx, &(b_idx, h_idx)) in
                                    dof_sys.pilot_to_body_hub.iter().enumerate()
                                {
                                    let pi = n_free_nodal + p_idx;
                                    ls_cand.q[p_idx] += s * ls_prev.dy_red[pi];
                                    ls_cand.q_ddot[p_idx] =
                                        c0 * (ls_cand.q[p_idx] - q_tilde[p_idx]);
                                    ls_cand.q_dot[p_idx] = q_dot_tilde[p_idx]
                                        + c1 * (ls_cand.q[p_idx] - q_tilde[p_idx]);
                                    bodies[b_idx].hubs[h_idx].apply_kinematics_to_nodes(
                                        &bodies[b_idx].mesh,
                                        &bodies[b_idx].active_nodes,
                                        ls_cand.q[p_idx],
                                        ls_cand.q_dot[p_idx],
                                        ls_cand.q_ddot[p_idx],
                                        &mut ls_cand.u[b_idx],
                                        &mut ls_cand.v[b_idx],
                                        &mut ls_cand.a[b_idx],
                                    );
                                }
                                dof_sys.refresh_pilot_weights(&bodies, &ls_cand.q);

                                let mut f_cand = Vec::with_capacity(bodies.len());
                                let mut gp_cand = Vec::with_capacity(bodies.len());
                                let mut rots_cand = Vec::with_capacity(bodies.len());
                                let mut we_cand = 0.0_f64;
                                let mut wp_cand = 0.0_f64;
                                for (b, body) in bodies.iter().enumerate() {
                                    let (fi_b, gp_b, rots_b, we_b, wp_b) =
                                        evaluate_body_continuum_forces_ws(
                                            body,
                                            &ls_cand.u[b],
                                            &options,
                                            &mut single_force_ws[b],
                                        );
                                    f_cand.push(fi_b);
                                    gp_cand.push(gp_b);
                                    rots_cand.push(rots_b);
                                    we_cand += we_b;
                                    wp_cand += wp_b;
                                }
                                let mut dummy = Vec::new();
                                let (contacts_c, ce_c) = evaluate_dynamic_contacts(
                                    &bodies,
                                    &work_pairs,
                                    &ls_cand.u,
                                    &ls_cand.v,
                                    step_dt,
                                    c1,
                                    t_next,
                                    &step_opts,
                                    Some(&overlap_state),
                                    &dof_sys.dof_maps,
                                    false,
                                    0.0,
                                    &mut f_cand,
                                    &mut dummy,
                                    frozen_contacts.as_deref(),
                                    None,
                                );
                                we_cand += ce_c;
                                let (crack_pts_c, crack_ce_c) = if any_crack_stencils {
                                    evaluate_dynamic_crack_self_contacts(
                                        &bodies,
                                        &ls_cand.u,
                                        &dof_sys.dof_maps,
                                        false,
                                        0.0,
                                        &mut f_cand,
                                        &mut dummy,
                                    )
                                } else {
                                    (Vec::new(), 0.0)
                                };
                                we_cand += crack_ce_c;
                                let mut pilots_cand = vec![0.0_f64; n_pilots];
                                for (p_idx, &(b_idx, h_idx)) in
                                    dof_sys.pilot_to_body_hub.iter().enumerate()
                                {
                                    let (q_eff_c, _) = bodies[b_idx].hubs[h_idx]
                                        .eval_pilot_effort_and_tangent(
                                            ls_cand.q[p_idx],
                                            ls_cand.q_dot[p_idx],
                                            t_next,
                                            c1,
                                            step_dt,
                                        );
                                    pilots_cand[p_idx] = q_eff_c;
                                }
                                let (rc_norm, _f_ref_c, rel_cand) = compute_hht_residual_into(
                                    &bodies,
                                    dof_sys,
                                    &ls_cand.v,
                                    &ls_cand.a,
                                    &f_cand,
                                    &f_ext_next,
                                    &c_v_prev,
                                    &pilots_cand,
                                    alpha,
                                    &options,
                                    &mut ls_res_ws,
                                );
                                if rc_norm.is_finite() && rc_norm < best_rc {
                                    best_rc = rc_norm;
                                    std::mem::swap(&mut u_trial, &mut ls_cand.u);
                                    std::mem::swap(&mut v_trial, &mut ls_cand.v);
                                    std::mem::swap(&mut a_trial, &mut ls_cand.a);
                                    std::mem::swap(&mut q_trial, &mut ls_cand.q);
                                    std::mem::swap(&mut q_dot_trial, &mut ls_cand.q_dot);
                                    std::mem::swap(&mut q_ddot_trial, &mut ls_cand.q_ddot);
                                    for b in 0..f_res_bodies.len().min(single_force_ws.len()) {
                                        single_force_ws[b].recycle(
                                            std::mem::take(&mut f_res_bodies[b]),
                                            std::mem::take(&mut trial_gp_bodies[b]),
                                            std::mem::take(&mut trial_rot_bodies[b]),
                                        );
                                    }
                                    f_res_bodies = f_cand;
                                    trial_gp_bodies = gp_cand;
                                    trial_rot_bodies = rots_cand;
                                    contacts = contacts_c;
                                    iter_crack_pts = crack_pts_c;
                                    iter_we = we_cand;
                                    iter_wp = wp_cand;
                                    pilot_efforts = pilots_cand;
                                    std::mem::swap(&mut res_ws.r_red, &mut ls_res_ws.r_red);
                                    r_norm = rc_norm;
                                    rel_res = rel_cand;
                                } else {
                                    for b in 0..f_cand.len().min(single_force_ws.len()) {
                                        single_force_ws[b].recycle(
                                            std::mem::take(&mut f_cand[b]),
                                            std::mem::take(&mut gp_cand[b]),
                                            std::mem::take(&mut rots_cand[b]),
                                        );
                                    }
                                }
                                if rc_norm.is_finite() && rc_norm < 0.98 * prev_r_norm {
                                    break;
                                }
                                s *= 0.5;
                            }
                            dof_sys.refresh_pilot_weights(&bodies, &q_trial);
                        }
                        ls_triggered_prev_iter = true;
                        consecutive_ls += 1;
                        step_ls_triggers += 1;
                        aa.reset();
                        last_applied_du = None;
                        if consecutive_ls >= 4
                            && iter >= 6
                            && rel_res > 0.25
                            && (work_pairs.is_empty() || frozen_contacts.is_some())
                            && step_dt > dt_min * 1.5
                            && step_bisections < options.max_bisections_per_step
                        {
                            for b in 0..f_res_bodies.len().min(single_force_ws.len()) {
                                single_force_ws[b].recycle(
                                    std::mem::take(&mut f_res_bodies[b]),
                                    std::mem::take(&mut trial_gp_bodies[b]),
                                    std::mem::take(&mut trial_rot_bodies[b]),
                                );
                            }
                            break;
                        }
                    } else {
                        consecutive_ls = 0;
                    }

                    if !r_norm.is_finite() {
                        break;
                    }
                    last_rel_res = rel_res;

                    if rel_res <= options.force_tolerance || r_norm <= 1e-11 {
                        converged = true;
                        final_f_res = f_res_bodies;
                        final_gp = trial_gp_bodies;
                        final_rots = trial_rot_bodies;
                        final_contacts = contacts;
                        if any_crack_stencils {
                            final_crack_pts = iter_crack_pts;
                        }
                        final_we = iter_we;
                        final_wp = iter_wp;
                        final_pilot_efforts = pilot_efforts;
                        break;
                    }

                    // Automatically enable Co-Rotated geometric stiffness K_geo(sigma) when trial
                    // stresses reach >= 1% of Young's modulus or when backtracking line search /
                    // slow Newton contraction indicates geometric nonlinearity (`P5-T23`).
                    if options.corotated && !step_opts.include_geometric_stiffness {
                        let high_stress_trial =
                            max_stress_to_modulus_ratio(&bodies, Some(&trial_gp_bodies))
                                >= AUTO_GEO_STIFFNESS_STRESS_RATIO;
                        let ls_or_slow_stagnation = trigger_ls
                            || (iter >= 3
                                && prev_r_norm.is_finite()
                                && r_norm > 0.5 * prev_r_norm);
                        if high_stress_trial || ls_or_slow_stagnation {
                            step_opts.include_geometric_stiffness = true;
                            tangent_assembled = false;
                            prebuilt_k_eff = None;
                            cached_ldlt_reuse_count = 0;
                            linear_cache.last_ldlt = None;
                            aa.reset();
                            last_applied_du = None;
                        }
                    }

                    // Solve K_eff * dy = R (reuse recent same-dt LDL^T with Anderson acceleration)
                    let mut dy_opt: Option<Vec<f64>> = None;
                    let reusable_ldlt = linear_cache.last_ldlt_age <= 8
                        && last_ldlt_active_elems == curr_active_elems
                        && linear_cache.last_ldlt_dt > 0.0
                        && (linear_cache.last_ldlt_dt - step_dt).abs() <= 1e-12 * step_dt;
                    let is_stale_prev_step = linear_cache.last_ldlt_age >= 1;
                    // Both current-step and previous-step LDL^T factors share the same 8-iteration
                    // Modified-Newton cap; stale previous-step factors are separately gated by the
                    // stricter `contraction_ok` criterion below so non-contracting steps refactor immediately.
                    const MAX_CACHED_LDLT_REUSE: usize = 8;
                    let contraction_ok = if is_stale_prev_step {
                        (iter == 0 && can_reuse_prev_step_ldlt)
                            || (prev_r_norm.is_finite()
                                && (r_norm <= 0.72 * prev_r_norm
                                    || (rel_res <= 5e-4 && r_norm <= 0.90 * prev_r_norm)))
                    } else if use_single_fast {
                        prev_r_norm.is_finite()
                            && ((iter == 1 && r_norm <= 1.35 * prev_r_norm)
                                || r_norm <= 0.99 * prev_r_norm
                                || (cached_ldlt_reuse_count < 3 && r_norm <= 1.20 * prev_r_norm)
                                || (aa.is_active()
                                    && r0_step_norm.is_finite()
                                    && r_norm <= 0.25 * r0_step_norm
                                    && r_norm <= 1.5 * prev_r_norm))
                    } else {
                        prev_r_norm.is_finite()
                            && (r_norm <= 0.65 * prev_r_norm
                                || (iter == 1 && r_norm <= 1.05 * prev_r_norm))
                    };
                    let has_self_contact = work_pairs.iter().any(|p| {
                        matches!(
                            p,
                            ContactPairSpec::DeformablePair { body_a, body_b, .. } if body_a == body_b
                        )
                    });
                    let has_symmetric_contact = work_pairs.iter().any(|p| {
                        matches!(
                            p,
                            ContactPairSpec::DeformablePair {
                                body_a,
                                body_b,
                                symmetric,
                                ..
                            } if body_a == body_b || *symmetric
                        )
                    });
                    let allow_mod_newton = eval_forces_only
                        && !any_crack_stencils
                        && !has_self_contact
                        && reusable_ldlt
                        && !ls_triggered_prev_iter
                        && cached_ldlt_reuse_count < MAX_CACHED_LDLT_REUSE
                        && contraction_ok;
                    if allow_mod_newton {
                        if let Some(factor) = linear_cache.last_ldlt.as_ref() {
                            if factor.dimension() == n_red {
                                linear_cache.scratch.solve_work.resize(n_red, 0.0);
                                res_ws.mod_cand.resize(n_red, 0.0);
                                factor.solve_into(
                                    &res_ws.r_red,
                                    &mut res_ws.mod_cand,
                                    &mut linear_cache.scratch.solve_work,
                                );
                                if res_ws.mod_cand.iter().all(|v| v.is_finite())
                                    && dot_slice(&res_ws.mod_cand, &res_ws.r_red) > 0.0
                                {
                                    cached_ldlt_reuse_count += 1;
                                    let accel = if let Some(ref du_prev) = last_applied_du {
                                        let dy_aa = aa.step(du_prev, &res_ws.mod_cand);
                                        let mod_sq = dot_slice(&res_ws.mod_cand, &res_ws.mod_cand);
                                        let aa_sq = dot_slice(&dy_aa, &dy_aa);
                                        if dot_slice(&dy_aa, &res_ws.r_red) > 0.0
                                            && aa_sq <= 12.25 * mod_sq
                                        {
                                            dy_aa
                                        } else {
                                            aa.reset_with_seed(&res_ws.mod_cand);
                                            res_ws.mod_cand.clone()
                                        }
                                    } else {
                                        aa.reset_with_seed(&res_ws.mod_cand);
                                        res_ws.mod_cand.clone()
                                    };
                                    dy_opt = Some(accel);
                                }
                            }
                        }
                    }

                    let dy_red = if let Some(dy) = dy_opt {
                        dy
                    } else {
                        cached_ldlt_reuse_count = 0;
                        let k_eff = if let Some(k_mat) = prebuilt_k_eff {
                            k_mat
                        } else if !tangent_assembled
                            && use_single_fast
                            && cached_single_csr.as_ref().is_some_and(|c| {
                                c.n_red == n_red && c.active_elements == bodies[0].active_elements
                            })
                        {
                            let cached = cached_single_csr.as_mut().expect("fast_hit verified");
                            let (_, k_mat) = cached.assemble(
                                &bodies[0],
                                &u_trial[0],
                                &step_opts,
                                1.0 + alpha,
                                m_scale,
                                ck_scale,
                                false,
                            );
                            k_mat
                        } else {
                            if !tangent_assembled {
                                row_entries = vec![Vec::with_capacity(96); n_red];
                                let mut dummy_f = Vec::with_capacity(bodies.len());
                                for (b, body) in bodies.iter().enumerate() {
                                    let (f_int, _, _, _, _) = evaluate_body_continuum(
                                        body,
                                        &u_trial[b],
                                        &step_opts,
                                        true,
                                        &dof_sys.dof_maps[b],
                                        1.0 + alpha,
                                        &mut row_entries,
                                    );
                                    dummy_f.push(f_int);

                                    add_csr_to_reduced_rows(
                                        &body.mass_matrix,
                                        &dof_sys.dof_maps[b],
                                        m_scale,
                                        &mut row_entries,
                                    );
                                    if ck_scale.abs() > 0.0 {
                                        if let Some(ref k0) = body.rayleigh_k0 {
                                            add_csr_to_reduced_rows(
                                                k0,
                                                &dof_sys.dof_maps[b],
                                                ck_scale,
                                                &mut row_entries,
                                            );
                                        }
                                    }
                                }
                                let freeze_iter = if has_self_contact || has_symmetric_contact {
                                    4
                                } else {
                                    8
                                };
                                let capture_this_iter = (iter >= freeze_iter || consecutive_ls >= 2)
                                    && frozen_contacts.is_none()
                                    && !work_pairs.is_empty();
                                let mut captured_frozen = Vec::new();
                                let _ = evaluate_dynamic_contacts(
                                    &bodies,
                                    &work_pairs,
                                    &u_trial,
                                    &v_trial,
                                    step_dt,
                                    c1,
                                    t_next,
                                    &step_opts,
                                    Some(&overlap_state),
                                    &dof_sys.dof_maps,
                                    true,
                                    1.0 + alpha,
                                    &mut dummy_f,
                                    &mut row_entries,
                                    frozen_contacts.as_deref(),
                                    if capture_this_iter {
                                        Some(&mut captured_frozen)
                                    } else {
                                        None
                                    },
                                );
                                if capture_this_iter && !captured_frozen.is_empty() {
                                    frozen_contacts = Some(captured_frozen);
                                }
                                if any_crack_stencils {
                                    let _ = evaluate_dynamic_crack_self_contacts(
                                        &bodies,
                                        &u_trial,
                                        &dof_sys.dof_maps,
                                        true,
                                        1.0 + alpha,
                                        &mut dummy_f,
                                        &mut row_entries,
                                    );
                                }
                                for (p_idx, &(b_idx, h_idx)) in
                                    dof_sys.pilot_to_body_hub.iter().enumerate()
                                {
                                    let hub = &bodies[b_idx].hubs[h_idx];
                                    let (_, k_pilot) = hub.eval_pilot_effort_and_tangent(
                                        q_trial[p_idx],
                                        q_dot_trial[p_idx],
                                        t_next,
                                        c1,
                                        step_dt,
                                    );
                                    let pi = n_free_nodal + p_idx;
                                    let k_scaled = (1.0 + alpha) * k_pilot;
                                    if k_scaled.abs() > 1e-25 {
                                        row_entries[pi].push((pi, k_scaled));
                                    }
                                }
                                add_revolute_hub_geometric_stiffness(
                                    &bodies,
                                    dof_sys,
                                    &q_trial,
                                    &q_dot_trial,
                                    &q_ddot_trial,
                                    &v_trial,
                                    &a_trial,
                                    &f_res_bodies,
                                    &f_ext_next,
                                    &c_v_prev,
                                    alpha,
                                    c1,
                                    &step_opts,
                                    &mut row_entries,
                                );
                            }
                            let built = CsrMatrix::from_row_entries(n_red, n_red, row_entries);
                            if use_single_fast {
                                cached_single_csr = Some(CachedSingleBodyTangentCsr::build(
                                    &bodies[0],
                                    &dof_sys.dof_maps[0],
                                    &built,
                                ));
                            }
                            built
                        };
                        let mut iter_solver_opts = options.linear_solver_options;
                        if options.linear_solver != LinearSolverKind::SparseDirectLdlt {
                            iter_solver_opts.tolerance = (0.05 * rel_res)
                                .clamp(options.linear_solver_options.tolerance, 1e-3);
                        }
                        let sym_matches = linear_cache
                            .symbolic_ldlt
                            .as_ref()
                            .is_some_and(|s| s.matches(&k_eff));
                        let pcg_precond_sol = if !sym_matches
                            && options.linear_solver == LinearSolverKind::Auto
                            && !any_crack_stencils
                            && !has_self_contact
                            && last_ldlt_active_elems == curr_active_elems
                            && linear_cache.last_ldlt_age <= 8
                            && linear_cache.last_ldlt_dt > 0.0
                            && (linear_cache.last_ldlt_dt - step_dt).abs() <= 0.35 * step_dt
                        {
                            if let Some(precond) = linear_cache.last_ldlt.as_ref() {
                                let pcg_tol = (0.05 * rel_res)
                                    .clamp(options.linear_solver_options.tolerance, 1e-4);
                                solve_pcg_with_ldlt_precond(
                                    &k_eff,
                                    precond,
                                    &res_ws.r_red,
                                    pcg_tol,
                                    48,
                                    &mut linear_cache.pcg_scratch,
                                )
                            } else {
                                None
                            }
                        } else {
                            None
                        };

                        if let Some((sol, _pcg_iters)) = pcg_precond_sol {
                            if use_single_fast {
                                if let Some(cached) = cached_single_csr.as_mut() {
                                    cached.reusable_k_eff = Some(k_eff);
                                }
                            }
                            aa.reset_with_seed(&sol);
                            sol
                        } else {
                            step_factors_used += 1;
                            let Ok(sol) = solve_spd_newton_cached(
                                &k_eff,
                                &res_ws.r_red,
                                options.linear_solver,
                                iter_solver_opts,
                                &mut linear_cache,
                            ) else {
                                if use_single_fast {
                                    if let Some(cached) = cached_single_csr.as_mut() {
                                        cached.reusable_k_eff = Some(k_eff);
                                    }
                                }
                                break;
                            };
                            linear_cache.last_ldlt_dt = step_dt;
                            linear_cache.last_ldlt_age = 0;
                            last_ldlt_active_elems = curr_active_elems;
                            if use_single_fast {
                                if let Some(cached) = cached_single_csr.as_mut() {
                                    cached.reusable_k_eff = Some(k_eff);
                                }
                            }
                            aa.reset_with_seed(&sol);
                            sol
                        }
                    };

                    for b in 0..f_res_bodies.len().min(single_force_ws.len()) {
                        single_force_ws[b].recycle(
                            std::mem::take(&mut f_res_bodies[b]),
                            std::mem::take(&mut trial_gp_bodies[b]),
                            std::mem::take(&mut trial_rot_bodies[b]),
                        );
                    }

                    ls_triggered_prev_iter = false;
                    last_applied_du = Some(dy_red.clone());
                    prev_r_norm = r_norm;
                    if options.enable_line_search {
                        ls_prev.save_with_dy(
                            TrialKinematicsRef {
                                u: &u_trial,
                                v: &v_trial,
                                a: &a_trial,
                                q: &q_trial,
                                q_dot: &q_dot_trial,
                                q_ddot: &q_ddot_trial,
                            },
                            &dy_red,
                        );
                    }

                    let mut du_norm_sq = 0.0_f64;
                    let mut u_norm_sq = 0.0_f64;
                    for (fi, &(b, d)) in dof_sys.free_to_body_dof.iter().enumerate() {
                        let delta = dy_red[fi];
                        u_trial[b][d] += delta;
                        a_trial[b][d] = c0 * (u_trial[b][d] - u_tilde[b][d]);
                        v_trial[b][d] = v_tilde[b][d] + c1 * (u_trial[b][d] - u_tilde[b][d]);
                        du_norm_sq += delta * delta;
                        u_norm_sq += u_trial[b][d] * u_trial[b][d];
                    }
                    for (p_idx, &(b_idx, h_idx)) in dof_sys.pilot_to_body_hub.iter().enumerate() {
                        let pi = n_free_nodal + p_idx;
                        let dq = dy_red[pi];
                        q_trial[p_idx] += dq;
                        q_ddot_trial[p_idx] = c0 * (q_trial[p_idx] - q_tilde[p_idx]);
                        q_dot_trial[p_idx] =
                            q_dot_tilde[p_idx] + c1 * (q_trial[p_idx] - q_tilde[p_idx]);
                        du_norm_sq += dq * dq;
                        u_norm_sq += q_trial[p_idx] * q_trial[p_idx];
                        bodies[b_idx].hubs[h_idx].apply_kinematics_to_nodes(
                            &bodies[b_idx].mesh,
                            &bodies[b_idx].active_nodes,
                            q_trial[p_idx],
                            q_dot_trial[p_idx],
                            q_ddot_trial[p_idx],
                            &mut u_trial[b_idx],
                            &mut v_trial[b_idx],
                            &mut a_trial[b_idx],
                        );
                    }

                    // Secondary displacement increment check: always require a bounded force residual
                    // (or floating-point K*u cancellation noise floor during zero-force rigid motion)
                    // and scale u_scale from the actual displacement norm (never a 1.0 m floor).
                    let du_norm = du_norm_sq.sqrt();
                    let u_scale = u_norm_sq.sqrt().max(1e-12);
                    let f_cancel_floor: f64 = bodies
                        .iter()
                        .enumerate()
                        .map(|(b, body)| {
                            let ub_norm = norm_slice(&u_trial[b]);
                            let h_b = body.surface.char_edge_len.max(1e-4);
                            body.material.youngs_modulus_pa * h_b * ub_norm
                        })
                        .sum();
                    let at_roundoff_floor =
                        r_norm.is_finite() && r_norm <= (1e-12 * f_cancel_floor).max(1e-11);
                    if du_norm.is_finite()
                        && rel_res.is_finite()
                        && ((du_norm <= 1e-11 * u_scale
                            && iter >= 1
                            && (rel_res <= 2.5 * options.force_tolerance || at_roundoff_floor))
                            || (iter >= 6
                                && du_norm <= 1e-9 * u_scale
                                && (rel_res <= 2.5 * options.force_tolerance || at_roundoff_floor)))
                    {
                        dof_sys.refresh_pilot_weights(&bodies, &q_trial);
                        // Re-evaluate final forces/energies at converged u_trial
                        let mut dummy = Vec::new();
                        let mut f_final = Vec::with_capacity(bodies.len());
                        let mut gp_final = Vec::with_capacity(bodies.len());
                        let mut rot_final = Vec::with_capacity(bodies.len());
                        let mut we_f = 0.0;
                        let mut wp_f = 0.0;
                        for (b, body) in bodies.iter().enumerate() {
                            let (fi_b, gp, rots, we, wp) = evaluate_body_continuum_forces_ws(
                                body,
                                &u_trial[b],
                                &options,
                                &mut single_force_ws[b],
                            );
                            f_final.push(fi_b);
                            gp_final.push(gp);
                            rot_final.push(rots);
                            we_f += we;
                            wp_f += wp;
                        }
                        let (contacts_f, ce_f) = evaluate_dynamic_contacts(
                            &bodies,
                            &work_pairs,
                            &u_trial,
                            &v_trial,
                            step_dt,
                            c1,
                            t_next,
                            &step_opts,
                            Some(&overlap_state),
                            &dof_sys.dof_maps,
                            false,
                            0.0,
                            &mut f_final,
                            &mut dummy,
                            frozen_contacts.as_deref(),
                            None,
                        );
                        let (crack_pts_f, crack_ce_f) = if any_crack_stencils {
                            evaluate_dynamic_crack_self_contacts(
                                &bodies,
                                &u_trial,
                                &dof_sys.dof_maps,
                                false,
                                0.0,
                                &mut f_final,
                                &mut dummy,
                            )
                        } else {
                            (Vec::new(), 0.0)
                        };
                        for (p_idx, &(b_idx, h_idx)) in
                            dof_sys.pilot_to_body_hub.iter().enumerate()
                        {
                            let (q_eff_f, _) = bodies[b_idx].hubs[h_idx]
                                .eval_pilot_effort_and_tangent(
                                    q_trial[p_idx],
                                    q_dot_trial[p_idx],
                                    t_next,
                                    c1,
                                    step_dt,
                                );
                            final_pilot_efforts[p_idx] = q_eff_f;
                        }
                        converged = true;
                        final_f_res = f_final;
                        final_gp = gp_final;
                        final_rots = rot_final;
                        final_contacts = contacts_f;
                        if any_crack_stencils {
                            final_crack_pts = crack_pts_f;
                        }
                        final_we = we_f + ce_f + crack_ce_f;
                        final_wp = wp_f;
                        break;
                    }
                    } // end Newton loop

                    if !converged && al_iter >= 1 {
                        if let Some((u_s, v_s, a_s, q_s, qd_s, qdd_s)) =
                            al_admissible_snapshot.take()
                        {
                            // `final_*` force/state buffers and `final_crack_*` telemetry still hold
                            // the values of the admissible AL iterate (they are only overwritten on
                            // Newton convergence), so restoring its kinematics is sufficient.
                            u_trial = u_s;
                            v_trial = v_s;
                            a_trial = a_s;
                            q_trial = q_s;
                            q_dot_trial = qd_s;
                            q_ddot_trial = qdd_s;
                            dof_sys.refresh_pilot_weights(&bodies, &q_trial);
                            converged = true;
                            crack_pen_converged = true;
                            break;
                        }
                    }

                    if !converged || !any_crack_stencils {
                        break;
                    }

                    // Augmented Lagrangian outer update for unilateral crack-bank self-contact (`P5-T57`)
                    let mut worst_crack_pen = 0.0_f64;
                    let mut total_lam_diff_sq = 0.0_f64;
                    let mut total_lam_norm_sq = 0.0_f64;
                    let mut any_crack_active = false;
                    for b in 0..bodies.len() {
                        if bodies[b].crack_stencils.is_empty() {
                            final_crack_pen_per_body[b] = 0.0;
                            final_crack_force_per_body[b] = 0.0;
                            continue;
                        }
                        let def_pos_b: Vec<[f64; 3]> = bodies[b]
                            .mesh
                            .nodes
                            .iter()
                            .enumerate()
                            .map(|(nid, n)| {
                                let d0 = 3 * nid;
                                [
                                    n.position[0] + u_trial[b][d0],
                                    n.position[1] + u_trial[b][d0 + 1],
                                    n.position[2] + u_trial[b][d0 + 2],
                                ]
                            })
                            .collect();
                        let body_pen = measure_crack_self_penetration_for_body(
                            b,
                            &bodies[b].crack_pairs,
                            &bodies[b].mesh,
                            &def_pos_b,
                            Some(&bodies[b].active_elements),
                        );
                        final_crack_pen_per_body[b] = body_pen;
                        worst_crack_pen = worst_crack_pen.max(body_pen);
                        let body_force: f64 = final_crack_pts[b]
                            .iter()
                            .filter(|cp| cp.active && cp.t_n > 0.0)
                            .map(|cp| cp.t_n * cp.area)
                            .sum();
                        final_crack_force_per_body[b] = body_force;

                        let (lds, lns, act) = update_crack_self_contact_multipliers(
                            &mut bodies[b].crack_stencils,
                            &final_crack_pts[b],
                        );
                        total_lam_diff_sq += lds;
                        total_lam_norm_sq += lns;
                        any_crack_active |= act;
                    }

                    let rel_lam = if total_lam_norm_sq > 1e-12 {
                        (total_lam_diff_sq / total_lam_norm_sq).sqrt()
                    } else {
                        total_lam_diff_sq.sqrt()
                    };
                    let pen_ok = worst_crack_pen <= options.crack_max_penetration_tol;
                    let lam_ok = !any_crack_active || rel_lam <= 1e-2;
                    crack_pen_converged = pen_ok;
                    if pen_ok && lam_ok && (al_iter >= 1 || !any_crack_active) {
                        break;
                    }

                    let pen_stalled = worst_crack_pen > options.crack_max_penetration_tol
                        && worst_crack_pen > 0.4 * prev_crack_al_pen;
                    let lam_stalled = any_crack_active
                        && al_iter >= 2
                        && rel_lam > 1e-2
                        && rel_lam > 0.65 * prev_crack_rel_lam;
                    if pen_ok && lam_stalled {
                        // Penetration is already admissible and the Uzawa multipliers stagnate
                        // (active-set chattering of closing crack banks): escalating `eps_n` would
                        // only ill-condition the tangent without improving the constraint, so
                        // accept the current admissible iterate (`P5-T123`).
                        break;
                    }
                    if pen_ok {
                        al_admissible_snapshot = Some((
                            u_trial.clone(),
                            v_trial.clone(),
                            a_trial.clone(),
                            q_trial.clone(),
                            q_dot_trial.clone(),
                            q_ddot_trial.clone(),
                        ));
                    }
                    if pen_stalled || lam_stalled {
                        let mult = if pen_stalled { 3.0 } else { 2.0 };
                        for body in &mut bodies {
                            for st in &mut body.crack_stencils {
                                let cap_n = st.initial_eps_n * 1e4;
                                let cap_t = st.initial_eps_t * 1e4;
                                st.eps_n = (st.eps_n * mult).min(cap_n);
                                st.eps_t = (st.eps_t * mult).min(cap_t);
                            }
                        }
                    }
                    prev_crack_al_pen = worst_crack_pen;
                    prev_crack_rel_lam = rel_lam;
                }
                if converged && step_opts.include_geometric_stiffness {
                    sticky_geo_stiffness = true;
                }
            }

            // Check adaptive step-size criteria on plasticity & damage jumps
            let mut max_plastic_jump = 0.0_f64;
            let mut max_damage_jump = 0.0_f64;
            let mut trial_damage_updates: Vec<Vec<(usize, ElementDamageState, f64, bool)>> =
                vec![Vec::new(); bodies.len()];

            if converged {
                for (b, body) in bodies.iter().enumerate() {
                    if options.enable_plasticity {
                        for (gp_old, gp_new) in body.gp_states.iter().zip(final_gp[b].iter()) {
                            let dep = (gp_new.equivalent_plastic_strain
                                - gp_old.equivalent_plastic_strain)
                                .max(0.0);
                            max_plastic_jump = max_plastic_jump.max(dep);
                        }
                    }
                    if options.enable_fracture {
                        if let Some(dp) = body.damage_params {
                            let n_elems = body.elements.element_count();
                            for e_idx in 0..n_elems {
                                if !body.active_elements[e_idx] {
                                    continue;
                                }
                                let (eff_stress_world, ep_new, dep) = match &body.elements {
                                    DynamicElements::Tet4(_) => {
                                        let gp_old = &body.gp_states[e_idx];
                                        let gp_new = &final_gp[b][e_idx];
                                        let rot = Matrix3::from_row_slice(&[
                                            final_rots[b][e_idx][0][0],
                                            final_rots[b][e_idx][0][1],
                                            final_rots[b][e_idx][0][2],
                                            final_rots[b][e_idx][1][0],
                                            final_rots[b][e_idx][1][1],
                                            final_rots[b][e_idx][1][2],
                                            final_rots[b][e_idx][2][0],
                                            final_rots[b][e_idx][2][1],
                                            final_rots[b][e_idx][2][2],
                                        ]);
                                        let sw = rotate_voigt_stress(
                                            &rot,
                                            &Vector6::from(gp_new.stress),
                                        );
                                        (
                                            sw,
                                            gp_new.equivalent_plastic_strain,
                                            (gp_new.equivalent_plastic_strain
                                                - gp_old.equivalent_plastic_strain)
                                                .max(0.0),
                                        )
                                    }
                                    DynamicElements::Tet10(_) => {
                                        let base = e_idx * 4;
                                        let mut best_stress = Vector6::zeros();
                                        let mut best_ep = 0.0_f64;
                                        let mut best_dep = 0.0_f64;
                                        let mut best_primary = f64::NEG_INFINITY;
                                        let mut best_secondary = f64::NEG_INFINITY;
                                        for q in 0..4 {
                                            let gp_old = &body.gp_states[base + q];
                                            let gp_new = &final_gp[b][base + q];
                                            let r = final_rots[b][base + q];
                                            let rot = Matrix3::from_row_slice(&[
                                                r[0][0], r[0][1], r[0][2], r[1][0], r[1][1],
                                                r[1][2], r[2][0], r[2][1], r[2][2],
                                            ]);
                                            let sw_q = rotate_voigt_stress(
                                                &rot,
                                                &Vector6::from(gp_new.stress),
                                            );
                                            let vm = von_mises_from_voigt(&sw_q);
                                            let (primary, secondary) = match dp.failure_mode {
                                                mcp_cad_core::material::FailureMode::Brittle => {
                                                    let (p, _) = crate::damage::principal_stresses_and_directions(&sw_q);
                                                    (p[0], vm)
                                                }
                                                mcp_cad_core::material::FailureMode::Ductile => {
                                                    (gp_new.equivalent_plastic_strain, vm)
                                                }
                                            };
                                            if primary > best_primary
                                                || (primary == best_primary
                                                    && secondary > best_secondary)
                                            {
                                                best_primary = primary;
                                                best_secondary = secondary;
                                                best_stress = sw_q;
                                                best_ep = gp_new.equivalent_plastic_strain;
                                                best_dep = (gp_new.equivalent_plastic_strain
                                                    - gp_old.equivalent_plastic_strain)
                                                    .max(0.0);
                                            }
                                        }
                                        (best_stress, best_ep, best_dep)
                                    }
                                };
                                let upd = evaluate_element_damage(
                                    &body.damage_states[e_idx],
                                    &eff_stress_world,
                                    ep_new,
                                    dep,
                                    body.element_volumes[e_idx],
                                    &dp,
                                );
                                max_damage_jump = max_damage_jump.max(upd.delta_damage);
                                if upd.delta_damage > 0.0 || upd.newly_eroded {
                                    trial_damage_updates[b].push((
                                        e_idx,
                                        upd.state,
                                        upd.delta_fracture_energy_j,
                                        upd.newly_eroded,
                                    ));
                                }
                            }
                        }
                    }
                }
            }

            let sudden_event_bisect = converged
                && step_dt > dt_min * 1.5
                && step_bisections < options.max_bisections_per_step
                && (max_damage_jump > options.max_damage_jump_per_step
                    || max_plastic_jump > options.max_plastic_jump_per_step
                    || (any_crack_stencils && !crack_pen_converged));

            if !converged || sudden_event_bisect {
                // Roll back and bisect Δt
                for (b, body) in bodies.iter_mut().enumerate() {
                    body.restore(
                        &checkpoints[b],
                        options.mass_matrix_kind,
                        !work_pairs.is_empty(),
                    );
                }
                if step_dt <= dt_min * 1.01 || step_bisections >= options.max_bisections_per_step {
                    if converged {
                        // Accept at dt_min even with rapid fracture jump
                    } else {
                        return Err(FeaError::NewtonConvergenceFailed {
                            iterations: iters_used,
                            residual: last_rel_res,
                            tolerance: options.force_tolerance,
                        });
                    }
                } else {
                    let prev_dt = step_dt;
                    step_dt = (0.5 * step_dt).max(dt_min);
                    dt = step_dt;
                    step_bisections += 1;
                    total_bisections += 1;
                    let reason = if !converged {
                        "Newton non-convergence"
                    } else if any_crack_stencils && !crack_pen_converged {
                        "crack self-contact penetration"
                    } else if max_damage_jump > options.max_damage_jump_per_step {
                        "damage/fracture shock"
                    } else {
                        "plasticity jump"
                    };
                    events.push(DynamicTimelineEvent {
                        time_s: t_curr,
                        kind: "step_bisection".to_string(),
                        part_id: None,
                        description: format!(
                            "Adaptive Δt bisected {:.3e}s -> {:.3e}s ({reason})",
                            prev_dt, step_dt
                        ),
                    });
                    continue;
                }
            }

            // Compute HHT-α balanced hub reactions before overwriting prev-step force vectors (only when recording a frame)
            let is_final_step_pre = t_next >= options.total_time_s - 1e-12;
            let should_record_pre = frames.len() < max_frames
                && (is_final_step_pre
                    || options.output_interval_s <= 0.0
                    || (t_next - last_frame_time) >= options.output_interval_s - 1e-12);
            let step_hub_reactions = if should_record_pre && bodies.iter().any(|b| !b.hubs.is_empty()) {
                let step_hub_coords: Vec<Vec<(f64, f64)>> = bodies
                    .iter()
                    .enumerate()
                    .map(|(b_idx, body)| {
                        body.hubs
                            .iter()
                            .enumerate()
                            .map(|(h_idx, hub)| {
                                if hub.is_pilot() {
                                    let p_idx = dof_sys
                                        .pilot_to_body_hub
                                        .iter()
                                        .position(|&(pb, ph)| pb == b_idx && ph == h_idx)
                                        .expect("pilot index");
                                    (q_trial[p_idx], q_dot_trial[p_idx])
                                } else {
                                    let (qp, qdp, _) = prescribed_next[b_idx][h_idx];
                                    (qp, qdp)
                                }
                            })
                            .collect()
                    })
                    .collect();
                compute_all_hub_reactions(
                    &bodies,
                    &u_trial,
                    &v_trial,
                    &a_trial,
                    &final_f_res,
                    &f_ext_next,
                    &step_hub_coords,
                    alpha,
                    true,
                    Some(&c_v_prev),
                    &options,
                )
            } else {
                Vec::new()
            };

            // Accumulate pilot actuator work and commit hub states
            for (p_idx, &(b_idx, h_idx)) in dof_sys.pilot_to_body_hub.iter().enumerate() {
                let hub = &mut bodies[b_idx].hubs[h_idx];
                let dq = q_trial[p_idx] - hub.q;
                let q_avg = 0.5 * (hub.q_effort_prev + final_pilot_efforts[p_idx]);
                cumulative_ext_work += q_avg * dq;
                hub.q = q_trial[p_idx];
                hub.q_dot = q_dot_trial[p_idx];
                hub.q_ddot = q_ddot_trial[p_idx];
                hub.q_effort_prev = final_pilot_efforts[p_idx];
            }
            for (b_idx, body) in bodies.iter_mut().enumerate() {
                for (h_idx, hub) in body.hubs.iter_mut().enumerate() {
                    if !hub.is_pilot() {
                        let (qp, qdp, qddp) = prescribed_next[b_idx][h_idx];
                        hub.q = qp;
                        hub.q_dot = qdp;
                        hub.q_ddot = qddp;
                    }
                }
            }

            // Accept converged step: accumulate external work (trapezoidal) and commit states
            for (b, body) in bodies.iter_mut().enumerate() {
                for d in 0..body.u.len() {
                    let du = u_trial[b][d] - body.u[d];
                    let f_avg = 0.5 * (body.f_ext_prev[d] + f_ext_next[b][d]);
                    cumulative_ext_work += f_avg * du;
                }
                std::mem::swap(&mut body.u, &mut u_trial[b]);
                std::mem::swap(&mut body.v, &mut v_trial[b]);
                std::mem::swap(&mut body.a, &mut a_trial[b]);
                std::mem::swap(&mut body.f_int_prev, &mut final_f_res[b]);
                std::mem::swap(&mut body.f_ext_prev, &mut f_ext_next[b]);
                std::mem::swap(&mut body.gp_states, &mut final_gp[b]);
                std::mem::swap(&mut body.gp_rotations, &mut final_rots[b]);
                if b < single_force_ws.len() {
                    single_force_ws[b].recycle(
                        std::mem::take(&mut final_f_res[b]),
                        std::mem::take(&mut final_gp[b]),
                        std::mem::take(&mut final_rots[b]),
                    );
                }
                body.last_crack_self_penetration_m = final_crack_pen_per_body[b];
                body.last_crack_self_contact_force_n = final_crack_force_per_body[b];
                max_crack_self_pen_overall =
                    max_crack_self_pen_overall.max(final_crack_pen_per_body[b]);
                if !work_pairs.is_empty() {
                    body.surface.update_from_displacements(&body.mesh, &body.u);
                }
                if options.corotated && options.rayleigh_stiffness_beta.abs() > 1e-18 {
                    body.rebuild_rayleigh_k0(&options)?;
                }

                // Log first plastic yield event
                if !body.plastic_yield_logged
                    && body
                        .gp_states
                        .iter()
                        .any(|gp| gp.equivalent_plastic_strain > 1e-6)
                {
                    body.plastic_yield_logged = true;
                    events.push(DynamicTimelineEvent {
                        time_s: t_next,
                        kind: "plastic_yield".to_string(),
                        part_id: Some(body.part_id.clone()),
                        description: format!("Plastic yielding initiated in '{}'", body.part_id),
                    });
                }

                // Commit damage & element erosion / face splitting + detached fragment extraction
                let mut newly_eroded = Vec::new();
                let mut newly_failed_split = Vec::new();
                let pre_event_active: Vec<usize> = body
                    .active_elements
                    .iter()
                    .enumerate()
                    .filter_map(|(idx, &a)| if a { Some(idx) } else { None })
                    .collect();
                for &(e_idx, new_ds, d_gf, eroded_now) in &trial_damage_updates[b] {
                    if !body.crack_init_logged && new_ds.damage > 1e-4 {
                        body.crack_init_logged = true;
                        events.push(DynamicTimelineEvent {
                            time_s: t_next,
                            kind: "crack_initiation".to_string(),
                            part_id: Some(body.part_id.clone()),
                            description: format!(
                                "Local damage/crack initiated in '{}' (elem {}, D = {:.3})",
                                body.part_id, e_idx, new_ds.damage
                            ),
                        });
                    }
                    body.damage_states[e_idx] = new_ds;
                    body.cumulative_fracture_energy_j += d_gf;
                    if eroded_now && body.active_elements[e_idx] {
                        match body.fracture_topology_mode {
                            FractureTopologyMode::ElementErosion => {
                                body.active_elements[e_idx] = false;
                                body.eroded_elements.push(e_idx);
                                newly_eroded.push(e_idx);
                            }
                            FractureTopologyMode::FaceSplitting => {
                                // Keep element active (zero eroded mass!); schedule interior face split
                                body.damage_states[e_idx].eroded = true;
                                newly_failed_split.push(e_idx);
                            }
                        }
                    }
                }

                if !newly_eroded.is_empty() {
                    events.push(DynamicTimelineEvent {
                        time_s: t_next,
                        kind: "element_erosion".to_string(),
                        part_id: Some(body.part_id.clone()),
                        description: format!(
                            "Eroded {} element(s) in '{}' (total eroded: {})",
                            newly_eroded.len(),
                            body.part_id,
                            body.eroded_elements.len()
                        ),
                    });

                    // Detect detached connected components using exact momentum/inertia kinematics
                    let def_pos = body.deformed_positions_slice();
                    let nod_vel = body.nodal_velocities_slice();
                    let empty_splits = HashSet::new();
                    let (detached, cons_opt) = partition_fractured_body(
                        b,
                        &body.part_id,
                        total_steps + 1,
                        &body.mesh,
                        &def_pos,
                        &nod_vel,
                        body.density_kg_m3,
                        &mut body.active_elements,
                        &empty_splits,
                        &body.anchored_nodes,
                        &pre_event_active,
                        &newly_eroded,
                        options.min_fragment_elements,
                        &mut body.next_fragment_counter,
                        Some(&body.element_volumes),
                    );
                    if let Some(c) = cons_opt {
                        conservation_checks.push(c);
                    }
                    if !detached.is_empty() {
                        for frag in &detached {
                            events.push(DynamicTimelineEvent {
                                time_s: t_next,
                                kind: "fragment_detachment".to_string(),
                                part_id: Some(body.part_id.clone()),
                                description: format!(
                                    "Detached fragment '{}' ({} elems, {:.4} kg)",
                                    frag.fragment_id,
                                    frag.element_indices.len(),
                                    frag.kinematics.mass_kg
                                ),
                            });
                        }
                        all_detached_fragments.extend(detached);
                    }
                    body.recompute_active_nodes();
                    body.rebuild_mass_and_gravity(options.mass_matrix_kind);
                    body.rebuild_rayleigh_k0(&options)?;
                    body.update_hub_inertia_estimates();
                    if !work_pairs.is_empty() {
                        body.surface = DeformedSurfaceMesh::from_tetra_mesh_filtered(
                            &body.mesh,
                            Some(&body.active_elements),
                        );
                        body.surface.update_from_displacements(&body.mesh, &body.u);
                    }
                    // Refresh HHT previous-step force vectors after element erosion so
                    // -alpha * (f_ext_prev - f_int_prev) carries no phantom forces from removed elements.
                    body.f_ext_prev = body.external_force_at(t_next);
                    body.f_int_prev = evaluate_body_continuum_forces(body, &body.u, &options).0;
                    cached_single_dof_sys = None;
                    cached_single_csr = None;
                    linear_cache.last_ldlt = None;
                } else if !newly_failed_split.is_empty() {
                    let mut u_prev_scratch = body.u.clone();
                    let mut def_pos = body.deformed_positions_slice();
                    let (newly_split, duplicated_nodes) = apply_face_splitting_step_with_map(
                        b,
                        &mut body.mesh,
                        &mut body.u,
                        &mut u_prev_scratch,
                        &mut def_pos,
                        &body.active_elements,
                        &body.damage_states,
                        &newly_failed_split,
                        &mut body.split_faces,
                        &mut body.crack_pairs,
                        &body.anchored_nodes,
                        options.face_split_normal_alignment,
                    );
                    if newly_split > 0 {
                        events.push(DynamicTimelineEvent {
                            time_s: t_next,
                            kind: "face_splitting".to_string(),
                            part_id: Some(body.part_id.clone()),
                            description: format!(
                                "Split {} interior face(s) in '{}' ({} duplicated node(s), total split: {})",
                                newly_split,
                                body.part_id,
                                duplicated_nodes.len(),
                                body.split_faces.len()
                            ),
                        });

                        if !duplicated_nodes.is_empty() {
                            for &(orig_nid, new_nid) in &duplicated_nodes {
                                let d0 = 3 * orig_nid;
                                body.v
                                    .extend_from_slice(&[body.v[d0], body.v[d0 + 1], body.v[d0 + 2]]);
                                body.a
                                    .extend_from_slice(&[body.a[d0], body.a[d0 + 1], body.a[d0 + 2]]);
                                body.f_int_prev.extend_from_slice(&[0.0, 0.0, 0.0]);
                                body.f_ext_prev.extend_from_slice(&[0.0, 0.0, 0.0]);
                                body.boundary.nodal_forces.push([0.0, 0.0, 0.0]);
                                let act_orig = body.active_nodes.get(orig_nid).copied().unwrap_or(true);
                                body.active_nodes.push(act_orig);

                                // Propagate duplicated slave nodes to active contact pairs & overlap offsets
                                for (pair_idx, pair) in work_pairs.iter_mut().enumerate() {
                                    match pair {
                                        ContactPairSpec::DeformableToRigid {
                                            body_idx,
                                            slave_nodes,
                                            ..
                                        } if *body_idx == b => {
                                            if let Some(list) = slave_nodes {
                                                if list.contains(&orig_nid) && !list.contains(&new_nid) {
                                                    list.push(new_nid);
                                                }
                                            }
                                            if let Some(&off) =
                                                overlap_state.offsets.get(&(pair_idx, b, orig_nid))
                                            {
                                                overlap_state
                                                    .offsets
                                                    .insert((pair_idx, b, new_nid), off);
                                            }
                                        }
                                        ContactPairSpec::DeformablePair {
                                            body_a,
                                            body_b,
                                            slave_a_nodes,
                                            slave_b_nodes,
                                            ..
                                        } => {
                                            if *body_a == b {
                                                if let Some(list) = slave_a_nodes {
                                                    if list.contains(&orig_nid)
                                                        && !list.contains(&new_nid)
                                                    {
                                                        list.push(new_nid);
                                                    }
                                                }
                                            }
                                            if *body_b == b {
                                                if let Some(list) = slave_b_nodes {
                                                    if list.contains(&orig_nid)
                                                        && !list.contains(&new_nid)
                                                    {
                                                        list.push(new_nid);
                                                    }
                                                }
                                            }
                                            if *body_a == b || *body_b == b {
                                                if let Some(&off) = overlap_state
                                                    .offsets
                                                    .get(&(pair_idx, b, orig_nid))
                                                {
                                                    overlap_state
                                                        .offsets
                                                        .insert((pair_idx, b, new_nid), off);
                                                }
                                            }
                                        }
                                        _ => {}
                                    }
                                }
                            }
                            body.elements = DynamicElements::from_mesh(&body.mesh)?;
                        }

                        // Detect detached connected components with ZERO eroded elements
                        let nod_vel = body.nodal_velocities_slice();
                        let (detached, cons_opt) = partition_fractured_body(
                            b,
                            &body.part_id,
                            total_steps + 1,
                            &body.mesh,
                            &def_pos,
                            &nod_vel,
                            body.density_kg_m3,
                            &mut body.active_elements,
                            &body.split_faces,
                            &body.anchored_nodes,
                            &pre_event_active,
                            &[],
                            options.min_fragment_elements,
                            &mut body.next_fragment_counter,
                            Some(&body.element_volumes),
                        );
                        if let Some(c) = cons_opt {
                            conservation_checks.push(c);
                        }
                        if !detached.is_empty() {
                            for frag in &detached {
                                events.push(DynamicTimelineEvent {
                                    time_s: t_next,
                                    kind: "fragment_detachment".to_string(),
                                    part_id: Some(body.part_id.clone()),
                                    description: format!(
                                        "Detached fragment '{}' ({} elems, {:.4} kg, zero mass erosion)",
                                        frag.fragment_id,
                                        frag.element_indices.len(),
                                        frag.kinematics.mass_kg
                                    ),
                                });
                            }
                            all_detached_fragments.extend(detached);
                        }

                        body.recompute_active_nodes();
                        body.rebuild_mass_and_gravity(options.mass_matrix_kind);
                        body.rebuild_rayleigh_k0(&options)?;
                        body.update_hub_inertia_estimates();
                        if !work_pairs.is_empty() || !duplicated_nodes.is_empty() {
                            body.surface = DeformedSurfaceMesh::from_tetra_mesh(&body.mesh);
                            body.surface.update_from_displacements(&body.mesh, &body.u);
                        }

                        let crack_contact_opts = ContactSolverOptions {
                            penalty_scale: options.contact_penalty_scale,
                            max_penetration_tol: options.crack_max_penetration_tol,
                            ..ContactSolverOptions::default()
                        };
                        body.crack_stencils = build_crack_self_contact_stencils_for_body(
                            b,
                            &body.mesh,
                            &body.material,
                            &body.crack_pairs,
                            Some(&body.active_elements),
                            &body.crack_stencils,
                            crack_contact_opts,
                            options.crack_self_contact_friction,
                        );

                        // Refresh split-mesh HHT previous-step force vectors so -alpha * (f_ext_prev - f_int_prev)
                        // is balanced across both newly separated crack banks.
                        body.f_ext_prev = body.external_force_at(t_next);
                        body.f_int_prev =
                            evaluate_body_continuum_forces(body, &body.u, &options).0;

                        cached_single_dof_sys = None;
                        cached_single_csr = None;
                        linear_cache.last_ldlt = None;
                    }
                }
            }

            // Decay initial contact gap offsets monotonically as previously overlapping nodes separate (`P5-T23`)
            if !work_pairs.is_empty() {
                decay_initial_contact_overlaps_after_step(&bodies, &work_pairs, &mut overlap_state);
            }

            // Log first contact impact event
            let has_contact = !final_contacts.is_empty();
            if has_contact && !prev_had_contact {
                let peak_fn = final_contacts
                    .iter()
                    .map(|c| c.normal_force_n)
                    .fold(0.0_f64, f64::max);
                events.push(DynamicTimelineEvent {
                    time_s: t_next,
                    kind: "contact_impact".to_string(),
                    part_id: None,
                    description: format!(
                        "Dynamic contact engaged ({} active points, peak F_n = {:.2} N)",
                        final_contacts.len(),
                        peak_fn
                    ),
                });
            }
            prev_had_contact = has_contact;

            t_curr = t_next;
            total_steps += 1;
            total_newton_iterations += iters_used;
            min_dt_used = min_dt_used.min(step_dt);
            max_dt_used = max_dt_used.max(step_dt);

            // Compute energy balance & drift
            let ke: f64 = bodies.iter().map(BodyRuntime::kinetic_energy).sum();
            let ef: f64 = bodies.iter().map(|b| b.cumulative_fracture_energy_j).sum();
            let mech_e = ke + final_we;
            if initial_mech_energy > 1e-18 {
                let drift_pct =
                    ((mech_e - initial_mech_energy).abs() / initial_mech_energy) * 100.0;
                max_energy_drift_pct = max_energy_drift_pct.max(drift_pct);
            }

            let is_final_step = t_curr >= options.total_time_s - 1e-12;
            let should_record = frames.len() < max_frames
                && (is_final_step
                    || options.output_interval_s <= 0.0
                    || (t_curr - last_frame_time) >= options.output_interval_s - 1e-12);

            if should_record {
                last_frame_time = t_curr;
                let frame_idx = frames.len();
                let body_frames: Vec<DynamicBodyFrame> =
                    bodies.iter().map(BodyRuntime::build_frame_snapshot).collect();
                frames.push(DynamicFrameSnapshot {
                    frame_index: frame_idx,
                    time_s: t_curr,
                    dt_used_s: step_dt,
                    newton_iterations: iters_used,
                    bodies: body_frames,
                    contact_forces: final_contacts,
                    detached_fragments: all_detached_fragments.clone(),
                    energy: DynamicEnergyBalance {
                        kinetic_j: ke,
                        elastic_j: final_we,
                        plastic_j: final_wp,
                        fracture_j: ef,
                        external_work_j: cumulative_ext_work,
                        total_mechanical_j: mech_e,
                        total_energy_j: mech_e + final_wp + ef,
                    },
                    hub_reactions: step_hub_reactions,
                });
                if let Some(cb_f) = frame_cb.as_mut() {
                    cb_f(&frames[frame_idx]);
                }
            }

            if let Some(cb) = progress_cb.as_mut() {
                let total_eroded: usize = bodies.iter().map(|b| b.eroded_elements.len()).sum();
                let peak_vm = frames
                    .last()
                    .map(|f| {
                        f.bodies
                            .iter()
                            .map(|b| b.max_von_mises_pa)
                            .fold(0.0_f64, f64::max)
                    })
                    .unwrap_or(0.0);
                cb(DynamicProgressUpdate {
                    time_s: t_curr,
                    total_time_s: options.total_time_s,
                    progress_pct: ((t_curr / options.total_time_s) * 100.0).clamp(0.0, 100.0),
                    step_count: total_steps,
                    frame_count: frames.len(),
                    current_dt_s: step_dt,
                    bisections: total_bisections,
                    eroded_elements: total_eroded,
                    detached_fragments: all_detached_fragments.len(),
                    max_von_mises_pa: peak_vm,
                });
            }

            if linear_cache.last_ldlt.is_some() {
                linear_cache.last_ldlt_age += 1;
            }

            prev_step_ls_count = step_ls_triggers;
            // Adaptive step growth after clean convergence (factorization-aware for ModNewton+AA)
            if step_bisections == 0
                && step_ls_triggers == 0
                && max_damage_jump < 0.05
                && max_plastic_jump < 0.02
            {
                if (step_factors_used <= 1 && iters_used <= 10) || iters_used <= 5 {
                    dt = (step_dt * 1.25).min(dt_max);
                    clean_step_streak = 0;
                } else if iters_used <= 14 && step_factors_used <= 2 {
                    clean_step_streak += 1;
                    if clean_step_streak >= 3 {
                        dt = (step_dt * 1.15).min(dt_max);
                        clean_step_streak = 0;
                    }
                } else {
                    clean_step_streak = 0;
                }
            } else {
                clean_step_streak = 0;
            }

            step_accepted = true;
        }
    }

    if !min_dt_used.is_finite() {
        min_dt_used = options.dt_initial_s;
    }
    let final_mech_energy = frames
        .last()
        .map(|f| f.energy.total_mechanical_j)
        .unwrap_or(initial_mech_energy);
    let cfl_ratio_max = if cfl_critical_dt_s > 1e-18 {
        max_dt_used / cfl_critical_dt_s
    } else {
        0.0
    };

    let total_eroded_elements: usize = bodies.iter().map(|b| b.eroded_elements.len()).sum();
    let total_split_faces: usize = bodies.iter().map(|b| b.split_faces.len()).sum();

    Ok(DynamicHhtReport {
        frames,
        events,
        all_detached_fragments,
        total_steps,
        total_newton_iterations,
        total_bisections,
        min_dt_used_s: min_dt_used,
        max_dt_used_s: max_dt_used,
        cfl_critical_dt_s,
        cfl_ratio_max,
        initial_total_energy_j: initial_mech_energy,
        final_total_energy_j: final_mech_energy,
        max_energy_drift_pct,
        cancelled,
        elapsed_ms: start_wall.elapsed().as_secs_f64() * 1000.0,
        total_eroded_elements,
        total_split_faces,
        max_crack_self_penetration_m: max_crack_self_pen_overall,
        conservation_checks,
    })
}

/// Convenience helper: maps a `part_id -> DynamicBodyFrame` for a given frame index.
pub fn frame_bodies_by_id(frame: &DynamicFrameSnapshot) -> HashMap<&str, &DynamicBodyFrame> {
    frame
        .bodies
        .iter()
        .map(|b| (b.part_id.as_str(), b))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_tet10_consistent_and_hrz_mass_conservation() {
        let mut total_consistent = 0.0;
        for a in 0..10 {
            for b in 0..10 {
                total_consistent += tet10_consistent_mass_scalar(a, b);
            }
        }
        assert!(
            (total_consistent - 1.0).abs() < 1e-14,
            "TET10 consistent mass entries must sum to 1.0, got {total_consistent}"
        );

        let total_hrz: f64 = (0..10).map(tet10_hrz_lumped_fraction).sum();
        assert!(
            (total_hrz - 1.0).abs() < 1e-14,
            "TET10 HRZ lumped mass fractions must sum to 1.0, got {total_hrz}"
        );
        for a in 0..10 {
            assert!(tet10_hrz_lumped_fraction(a) > 0.0);
        }
    }

    #[test]
    fn test_hht_parameters_unconditional_stability_bounds() {
        let opts_trapezoidal = HhtOptions {
            alpha: 0.0,
            ..HhtOptions::default()
        };
        assert!((opts_trapezoidal.beta() - 0.25).abs() < 1e-15);
        assert!((opts_trapezoidal.gamma() - 0.5).abs() < 1e-15);

        let opts_damped = HhtOptions {
            alpha: -0.3,
            ..HhtOptions::default()
        };
        assert!((opts_damped.beta() - 0.4225).abs() < 1e-15);
        assert!((opts_damped.gamma() - 0.8).abs() < 1e-15);

        // Out-of-range alpha clamped safely into [-0.3, 0.0]
        let opts_clamped = HhtOptions {
            alpha: -0.9,
            ..HhtOptions::default()
        };
        assert!((opts_clamped.clamped_alpha() - (-0.3)).abs() < 1e-15);
    }

    #[test]
    fn test_p5_t23_initial_overlap_offset_ramp_and_strict_policies() {
        let key: ContactOffsetKey = (0, 0, 7);
        let mut offsets = BTreeMap::new();
        offsets.insert(key, 2.5e-4);

        let st_offset = InitialContactOverlapState {
            mode: InitialContactOverlapMode::Offset,
            offsets: offsets.clone(),
            overlapping_node_count: 1,
            max_initial_penetration_m: 2.4e-4,
        };
        assert!((st_offset.effective_offset(key, 0.0, 1e-4) - 2.5e-4).abs() < 1e-15);
        assert!((st_offset.effective_offset(key, 0.01, 1e-4) - 2.5e-4).abs() < 1e-15);

        let st_ramp = InitialContactOverlapState {
            mode: InitialContactOverlapMode::RampIn { duration_s: 0.002 },
            offsets: offsets.clone(),
            overlapping_node_count: 1,
            max_initial_penetration_m: 2.4e-4,
        };
        assert!((st_ramp.effective_offset(key, 0.0, 1e-4) - 2.5e-4).abs() < 1e-15);
        assert!((st_ramp.effective_offset(key, 0.001, 1e-4) - 1.25e-4).abs() < 1e-12);
        assert!((st_ramp.effective_offset(key, 0.002, 1e-4) - 0.0).abs() < 1e-15);
        assert!((st_ramp.effective_offset(key, 0.005, 1e-4) - 0.0).abs() < 1e-15);

        let st_strict = InitialContactOverlapState {
            mode: InitialContactOverlapMode::Strict,
            offsets,
            overlapping_node_count: 1,
            max_initial_penetration_m: 2.4e-4,
        };
        assert_eq!(st_strict.effective_offset(key, 0.0, 1e-4), 0.0);
    }

    #[test]
    fn test_p5_t23_revolute_hub_geometric_stiffness_matches_finite_difference() {
        use crate::tetra_mesh::{TetElement, TetNode};
        use mcp_cad_core::material::MaterialRegistry;

        // Build a single-layer 2x1x1 hex block offset radially from pivot [0, 0, 0] along +X:
        // x in [0.02, 0.08], y in [-0.01, 0.01], z in [-0.01, 0.01]
        let (nx, ny, nz) = (2usize, 1usize, 1usize);
        let origin = [0.02, -0.01, -0.01];
        let dims = [0.06, 0.02, 0.02];
        let mut nodes = Vec::new();
        for k in 0..=nz {
            let z = origin[2] + dims[2] * (k as f64) / (nz as f64);
            for j in 0..=ny {
                let y = origin[1] + dims[1] * (j as f64) / (ny as f64);
                for i in 0..=nx {
                    let x = origin[0] + dims[0] * (i as f64) / (nx as f64);
                    nodes.push(TetNode::new(nodes.len(), [x, y, z]));
                }
            }
        }
        let idx = |i: usize, j: usize, k: usize| -> usize { (k * (ny + 1) + j) * (nx + 1) + i };
        let mut elements = Vec::new();
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let v000 = idx(i, j, k);
                    let v100 = idx(i + 1, j, k);
                    let v010 = idx(i, j + 1, k);
                    let v110 = idx(i + 1, j + 1, k);
                    let v001 = idx(i, j, k + 1);
                    let v101 = idx(i + 1, j, k + 1);
                    let v011 = idx(i, j + 1, k + 1);
                    let v111 = idx(i + 1, j + 1, k + 1);
                    let tets = [
                        [v000, v100, v110, v111],
                        [v000, v110, v010, v111],
                        [v000, v010, v011, v111],
                        [v000, v011, v001, v111],
                        [v000, v001, v101, v111],
                        [v000, v101, v100, v111],
                    ];
                    for mut tet in tets {
                        let p = tet.map(|n| Vector3::from(nodes[n].position));
                        if (p[1] - p[0]).dot(&(p[2] - p[0]).cross(&(p[3] - p[0]))) < 0.0 {
                            tet.swap(2, 3);
                        }
                        elements.push(TetElement::new(elements.len(), tet));
                    }
                }
            }
        }
        let mesh = TetrahedralMesh::new(nodes, elements);
        let reg = MaterialRegistry::new();
        let steel = reg.get("steel_structural_aisi1020").unwrap().clone();
        let j2 = J2MaterialParams::from_material(&steel).unwrap();

        let hub_spec = DynamicHubCoupling::Revolute {
            name: Some("test_rev".to_string()),
            pivot: [0.0, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
            selector: HubNodeSelector::AabbFace {
                face: crate::boundary::AabbFace::MinX,
                tolerance: 1e-6,
            },
            drive: DynamicRevoluteDrive::FreeTorque {
                applied_torque_nm: 15.0,
                viscous_damping_nm_s_per_rad: 0.2,
                torsional_stiffness_nm_per_rad: 50.0,
                reference_angle_rad: 0.0,
                limits: None,
            },
        };

        for mass_kind in [MassMatrixKind::Lumped, MassMatrixKind::Consistent] {
            let opts = HhtOptions {
                alpha: -0.05,
                mass_matrix_kind: mass_kind,
                rayleigh_mass_alpha: 12.0,
                rayleigh_stiffness_beta: 0.0,
                corotated: true,
                include_geometric_stiffness: true,
                enable_plasticity: false,
                enable_fracture: false,
                ..HhtOptions::default()
            };
            let alpha = opts.clamped_alpha();
            let beta = opts.beta();
            let gamma = opts.gamma();
            let dt = 2e-4;
            let c0 = 1.0 / (beta * dt * dt);
            let c1 = gamma / (beta * dt);

            let dyn_elems = DynamicElements::from_mesh(&mesh).unwrap();
            let elem_vols = dyn_elems.element_volumes();
            let n_nodes = mesh.node_count();
            let n_dofs = n_nodes * 3;
            let n_elems = dyn_elems.element_count();
            let resolved_bc = BoundaryConditions::new()
                .resolve_allowing_unconstrained(&mesh)
                .unwrap();
            let resolved_hub = ResolvedDynamicHub::from_spec(&hub_spec, &mesh, 0).unwrap();
            let eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

            let mut rt = BodyRuntime {
                body_idx: 0,
                part_id: "arm".to_string(),
                mesh: mesh.clone(),
                elements: dyn_elems,
                element_volumes: elem_vols,
                material: j2,
                density_kg_m3: steel.density_kg_m3,
                boundary: resolved_bc,
                hubs: vec![resolved_hub],
                gravity: [0.0, -9.81, 0.0],
                force_curve: TimeForceCurve::Constant(1.0),
                damage_params: None,
                fracture_topology_mode: FractureTopologyMode::ElementErosion,
                anchored_nodes: HashSet::new(),
                surface: DeformedSurfaceMesh::from_tetra_mesh(&mesh),
                mass_matrix: CsrMatrix::from_row_entries(n_dofs, n_dofs, vec![Vec::new(); n_dofs]),
                rayleigh_k0: None,
                gravity_force: vec![0.0; n_dofs],
                u: vec![0.0; n_dofs],
                v: vec![0.0; n_dofs],
                a: vec![0.0; n_dofs],
                f_int_prev: vec![0.0; n_dofs],
                f_ext_prev: vec![0.0; n_dofs],
                gp_states: vec![GaussPointState::default(); n_elems],
                gp_rotations: vec![eye; n_elems],
                damage_states: vec![ElementDamageState::default(); n_elems],
                active_elements: vec![true; n_elems],
                active_nodes: vec![true; n_nodes],
                eroded_elements: Vec::new(),
                split_faces: HashSet::new(),
                crack_pairs: Vec::new(),
                crack_stencils: Vec::new(),
                last_crack_self_penetration_m: 0.0,
                last_crack_self_contact_force_n: 0.0,
                plastic_yield_logged: false,
                crack_init_logged: false,
                cumulative_fracture_energy_j: 0.0,
                next_fragment_counter: 0,
            };
            rt.rebuild_mass_and_gravity(mass_kind);
            rt.update_hub_inertia_estimates();

            // Apply a large radial tensile stretch (15% strain => sigma ~ 0.15 E!) plus finite rotation
            let theta0 = 0.35_f64;
            let q_tilde = 0.33_f64;
            let q_dot_tilde = 18.0_f64;
            let q_dot0 = q_dot_tilde + c1 * (theta0 - q_tilde);
            let q_ddot0 = c0 * (theta0 - q_tilde);

            let mut u_base = vec![0.0; n_dofs];
            let mut v_base = vec![0.0; n_dofs];
            let mut a_base = vec![0.0; n_dofs];
            for i in 0..n_nodes {
                let p = Vector3::from(mesh.nodes[i].position);
                let p_stretched = Vector3::new(p.x * 1.15, p.y, p.z);
                let p_rot = rodrigues_rotate(Vector3::new(0.0, 0.0, 1.0), theta0, p_stretched);
                let u_i = p_rot - p;
                u_base[3 * i] = u_i.x;
                u_base[3 * i + 1] = u_i.y;
                u_base[3 * i + 2] = u_i.z;
                v_base[3 * i] = -q_dot0 * p_rot.y;
                v_base[3 * i + 1] = q_dot0 * p_rot.x;
                a_base[3 * i] = -q_ddot0 * p_rot.y - q_dot0 * q_dot0 * p_rot.x;
                a_base[3 * i + 1] = q_ddot0 * p_rot.x - q_dot0 * q_dot0 * p_rot.y;
            }
            rt.hubs[0].apply_kinematics_to_nodes(
                &rt.mesh,
                &rt.active_nodes,
                theta0,
                q_dot0,
                q_ddot0,
                &mut u_base,
                &mut v_base,
                &mut a_base,
            );
            // Also inject non-zero previous-step force to exercise the HHT -alpha * f_prev terms
            rt.f_int_prev = evaluate_body_continuum_forces(&rt, &u_base, &opts).0;
            for v in &mut rt.f_int_prev {
                *v *= 0.85;
            }
            let f_ext_next = vec![rt.external_force_at(dt)];
            rt.f_ext_prev = rt.external_force_at(0.0);
            let c_v_prev = vec![rt.damping_force(&v_base, &opts)];

            let bodies = vec![rt];
            let mut dof_sys = DynamicDofSystem::build(&bodies, Some(&[theta0]));
            let pi = dof_sys.n_free_nodal;

            // Helper to evaluate scalar pilot residual R_theta(theta) holding free nodal DOFs fixed
            let eval_r_theta = |theta: f64| -> f64 {
                let q_dot = q_dot_tilde + c1 * (theta - q_tilde);
                let q_ddot = c0 * (theta - q_tilde);
                let mut u_t = [u_base.clone()];
                let mut v_t = [v_base.clone()];
                let mut a_t = [a_base.clone()];
                bodies[0].hubs[0].apply_kinematics_to_nodes(
                    &bodies[0].mesh,
                    &bodies[0].active_nodes,
                    theta,
                    q_dot,
                    q_ddot,
                    &mut u_t[0],
                    &mut v_t[0],
                    &mut a_t[0],
                );
                let mut ds = DynamicDofSystem::build(&bodies, Some(&[theta]));
                ds.refresh_pilot_weights(&bodies, &[theta]);
                let (f_int, _, _, _, _) = evaluate_body_continuum_forces(&bodies[0], &u_t[0], &opts);
                let (q_eff, _) =
                    bodies[0].hubs[0].eval_pilot_effort_and_tangent(theta, q_dot, dt, c1, dt);
                let mut ws = ResidualWorkspace::default();
                let _ = compute_hht_residual_into(
                    &bodies,
                    &ds,
                    &v_t,
                    &a_t,
                    &[f_int],
                    &f_ext_next,
                    &c_v_prev,
                    &[q_eff],
                    alpha,
                    &opts,
                    &mut ws,
                );
                ws.r_red[pi]
            };

            let eps = 1e-7;
            let k_fd = -(eval_r_theta(theta0 + eps) - eval_r_theta(theta0 - eps)) / (2.0 * eps);

            // Assemble analytical tangent WITHOUT vs WITH add_revolute_hub_geometric_stiffness
            dof_sys.refresh_pilot_weights(&bodies, &[theta0]);
            let mut row_entries = vec![Vec::new(); dof_sys.n_reduced];
            let (f_int0, _, _, _, _) = evaluate_body_continuum(
                &bodies[0],
                &u_base,
                &opts,
                true,
                &dof_sys.dof_maps[0],
                1.0 + alpha,
                &mut row_entries,
            );
            let m_scale = c0 + (1.0 + alpha) * c1 * opts.rayleigh_mass_alpha;
            add_csr_to_reduced_rows(&bodies[0].mass_matrix, &dof_sys.dof_maps[0], m_scale, &mut row_entries);
            let (_, k_pilot) =
                bodies[0].hubs[0].eval_pilot_effort_and_tangent(theta0, q_dot0, dt, c1, dt);
            row_entries[pi].push((pi, (1.0 + alpha) * k_pilot));

            let k_without_hub_geo: f64 = row_entries[pi]
                .iter()
                .filter(|&&(col, _)| col == pi)
                .map(|&(_, v)| v)
                .sum();

            add_revolute_hub_geometric_stiffness(
                &bodies,
                &dof_sys,
                &[theta0],
                &[q_dot0],
                &[q_ddot0],
                &[v_base.clone()],
                &[a_base.clone()],
                &[f_int0],
                &f_ext_next,
                &c_v_prev,
                alpha,
                c1,
                &opts,
                &mut row_entries,
            );

            let k_with_hub_geo: f64 = row_entries[pi]
                .iter()
                .filter(|&&(col, _)| col == pi)
                .map(|&(_, v)| v)
                .sum();

            let rel_err_with = (k_with_hub_geo - k_fd).abs() / k_fd.abs().max(1.0);
            let rel_err_without = (k_without_hub_geo - k_fd).abs() / k_fd.abs().max(1.0);

            assert!(
                rel_err_with < 1e-5,
                "Revolute hub tangent ({mass_kind:?}) must match FD to < 1e-5: k_anal={k_with_hub_geo:.6e}, k_fd={k_fd:.6e}, rel_err={rel_err_with:.3e}"
            );
            assert!(
                rel_err_without > 1e-2,
                "Expected missing hub geometric stiffness to cause > 1% tangent error under 0.15E stress ({mass_kind:?}), got {rel_err_without:.3e}"
            );
        }
    }

    #[test]
    fn test_p5_t102_self_contact_overlap_decay_and_pass_weight_half() {
        use crate::tetra_mesh::{TetElement, TetNode};
        use mcp_cad_core::material::MaterialRegistry;

        let make_block = |origin: [f64; 3], dims: [f64; 3], nx: usize, ny: usize, nz: usize| {
            let mut nodes = Vec::new();
            for k in 0..=nz {
                let z = origin[2] + dims[2] * (k as f64) / (nz as f64);
                for j in 0..=ny {
                    let y = origin[1] + dims[1] * (j as f64) / (ny as f64);
                    for i in 0..=nx {
                        let x = origin[0] + dims[0] * (i as f64) / (nx as f64);
                        nodes.push(TetNode::new(nodes.len(), [x, y, z]));
                    }
                }
            }
            let idx = |i: usize, j: usize, k: usize| -> usize {
                (k * (ny + 1) + j) * (nx + 1) + i
            };
            let mut elements = Vec::new();
            for k in 0..nz {
                for j in 0..ny {
                    for i in 0..nx {
                        let v000 = idx(i, j, k);
                        let v100 = idx(i + 1, j, k);
                        let v010 = idx(i, j + 1, k);
                        let v110 = idx(i + 1, j + 1, k);
                        let v001 = idx(i, j, k + 1);
                        let v101 = idx(i + 1, j, k + 1);
                        let v011 = idx(i, j + 1, k + 1);
                        let v111 = idx(i + 1, j + 1, k + 1);
                        let tets = [
                            [v000, v100, v110, v111],
                            [v000, v110, v010, v111],
                            [v000, v010, v011, v111],
                            [v000, v011, v001, v111],
                            [v000, v001, v101, v111],
                            [v000, v101, v100, v111],
                        ];
                        for mut tet in tets {
                            let p = tet.map(|n| Vector3::from(nodes[n].position));
                            if (p[1] - p[0]).dot(&(p[2] - p[0]).cross(&(p[3] - p[0]))) < 0.0 {
                                tet.swap(2, 3);
                            }
                            elements.push(TetElement::new(elements.len(), tet));
                        }
                    }
                }
            }
            TetrahedralMesh::new(nodes, elements)
        };

        let make_runtime = |body_idx: usize, part_id: &str, mesh: TetrahedralMesh, j2: J2MaterialParams, density: f64| -> BodyRuntime {
            let dyn_elems = DynamicElements::from_mesh(&mesh).unwrap();
            let elem_vols = dyn_elems.element_volumes();
            let n_nodes = mesh.node_count();
            let n_dofs = n_nodes * 3;
            let n_elems = dyn_elems.element_count();
            let resolved_bc = BoundaryConditions::new()
                .resolve_allowing_unconstrained(&mesh)
                .unwrap();
            let eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            let mut rt = BodyRuntime {
                body_idx,
                part_id: part_id.to_string(),
                mesh: mesh.clone(),
                elements: dyn_elems,
                element_volumes: elem_vols,
                material: j2,
                density_kg_m3: density,
                boundary: resolved_bc,
                hubs: Vec::new(),
                gravity: [0.0, 0.0, 0.0],
                force_curve: TimeForceCurve::Constant(1.0),
                damage_params: None,
                fracture_topology_mode: FractureTopologyMode::ElementErosion,
                anchored_nodes: HashSet::new(),
                surface: DeformedSurfaceMesh::from_tetra_mesh(&mesh),
                mass_matrix: CsrMatrix::from_row_entries(n_dofs, n_dofs, vec![Vec::new(); n_dofs]),
                rayleigh_k0: None,
                gravity_force: vec![0.0; n_dofs],
                u: vec![0.0; n_dofs],
                v: vec![0.0; n_dofs],
                a: vec![0.0; n_dofs],
                f_int_prev: vec![0.0; n_dofs],
                f_ext_prev: vec![0.0; n_dofs],
                gp_states: vec![GaussPointState::default(); n_elems],
                gp_rotations: vec![eye; n_elems],
                damage_states: vec![ElementDamageState::default(); n_elems],
                active_elements: vec![true; n_elems],
                active_nodes: vec![true; n_nodes],
                eroded_elements: Vec::new(),
                split_faces: HashSet::new(),
                crack_pairs: Vec::new(),
                crack_stencils: Vec::new(),
                last_crack_self_penetration_m: 0.0,
                last_crack_self_contact_force_n: 0.0,
                plastic_yield_logged: false,
                crack_init_logged: false,
                cumulative_fracture_energy_j: 0.0,
                next_fragment_counter: 0,
            };
            rt.rebuild_mass_and_gravity(MassMatrixKind::Lumped);
            rt
        };

        let reg = MaterialRegistry::new();
        let steel = reg.get("steel_structural_aisi1020").unwrap().clone();
        let j2 = J2MaterialParams::from_material(&steel).unwrap();

        // Two identical slabs separated by 30 mm (> 2.6 * h ~ 22 mm) in reference space:
        // lower slab y in [0.0, 0.006], upper slab y in [0.036, 0.042].
        let lower_mesh = make_block([0.0, 0.0, 0.0], [0.024, 0.006, 0.016], 3, 1, 2);
        let upper_mesh = make_block([0.0, 0.036, 0.0], [0.024, 0.006, 0.016], 3, 1, 2);

        // Combined single mesh containing both slabs so `body_a == body_b == 0` exercises the
        // `is_self_contact` branch with identical nodal geometry to the two-body control.
        let n_lower = lower_mesh.node_count();
        let mut combined_nodes = lower_mesh.nodes.clone();
        for (idx, n) in upper_mesh.nodes.iter().enumerate() {
            combined_nodes.push(TetNode::new(n_lower + idx, n.position));
        }
        let mut combined_elems = lower_mesh.elements.clone();
        for (idx, e) in upper_mesh.elements.iter().enumerate() {
            combined_elems.push(TetElement::new(
                lower_mesh.elements.len() + idx,
                e.node_indices.map(|nid| nid + n_lower),
            ));
        }
        let combined_mesh = TetrahedralMesh::new(combined_nodes, combined_elems);

        // Shift upper slab down by 30.2 mm -> 0.2 mm interpenetration (y_upper_bot = 0.0058 < 0.006).
        let overlap_dy = -0.0302_f64;
        let mut u_self_overlap = vec![0.0; combined_mesh.node_count() * 3];
        for nid in n_lower..combined_mesh.node_count() {
            u_self_overlap[3 * nid + 1] = overlap_dy;
        }

        let mut rt_self = make_runtime(0, "self_body", combined_mesh.clone(), j2, steel.density_kg_m3);
        rt_self.surface.update_from_displacements(&rt_self.mesh, &u_self_overlap);

        let self_pair = [ContactPairSpec::DeformablePair {
            body_a: 0,
            body_b: 0,
            friction_coeff: 0.0,
            symmetric: false,
            slave_a_nodes: None,
            slave_b_nodes: None,
            search_distance: Some(0.004),
            max_normal_dot: None,
        }];
        let opts = HhtOptions {
            initial_overlap_mode: InitialContactOverlapMode::Offset,
            ..HhtOptions::default()
        };

        // 1. detect_initial_contact_overlaps (`is_self_contact` branch) detects the 0.2 mm overlap.
        let bodies_self = [rt_self];
        let mut overlap_state = detect_initial_contact_overlaps(&bodies_self, &self_pair, &opts);
        assert!(
            overlap_state.overlapping_node_count >= 8 && !overlap_state.offsets.is_empty(),
            "Expected self-contact overlap detection on both opposing faces, got count={}, offsets={}",
            overlap_state.overlapping_node_count,
            overlap_state.offsets.len()
        );
        assert!(
            (overlap_state.max_initial_penetration_m - 2e-4).abs() < 1e-6,
            "Expected max_initial_penetration_m ≈ 2e-4 m, got {:.6e}",
            overlap_state.max_initial_penetration_m
        );

        // 2. decay_initial_contact_overlaps_after_step (`is_self_contact` branch) shrinks/clears
        // offsets once the slabs separate back to reference coordinates.
        let mut bodies_separated = bodies_self;
        let u_zero_self = vec![0.0; combined_mesh.node_count() * 3];
        bodies_separated[0]
            .surface
            .update_from_displacements(&bodies_separated[0].mesh, &u_zero_self);
        decay_initial_contact_overlaps_after_step(&bodies_separated, &self_pair, &mut overlap_state);
        assert!(
            overlap_state.offsets.is_empty(),
            "Expected self-contact overlap offsets to clear after separation, remaining={}",
            overlap_state.offsets.len()
        );

        // 3. evaluate_dynamic_contacts: verify `pass_weight = 0.5` in self-contact (`symmetric: false`)
        // matches two-body `symmetric: true` (0.5) and equals exactly half of one-pass `symmetric: false` (1.0).
        let dof_self = DynamicDofSystem::build(&bodies_separated, None);
        let v_zero_self = vec![vec![0.0; combined_mesh.node_count() * 3]];
        let mut f_res_self = vec![vec![0.0; combined_mesh.node_count() * 3]];
        let mut rows_dummy = Vec::new();
        let (forces_self, energy_self) = evaluate_dynamic_contacts(
            &bodies_separated,
            &self_pair,
            &[u_self_overlap.clone()],
            &v_zero_self,
            opts.dt_initial_s,
            0.0,
            0.0,
            &opts,
            None,
            &dof_self.dof_maps,
            false,
            0.0,
            &mut f_res_self,
            &mut rows_dummy,
            None,
            None,
        );
        assert!(!forces_self.is_empty(), "Expected active self-contact points");
        let sum_up_self: f64 = forces_self
            .iter()
            .filter(|cf| cf.normal[1] > 0.5)
            .map(|cf| cf.normal_force_n)
            .sum();
        let sum_down_self: f64 = forces_self
            .iter()
            .filter(|cf| cf.normal[1] < -0.5)
            .map(|cf| cf.normal_force_n)
            .sum();
        assert!(
            sum_up_self > 10.0 && (sum_up_self - sum_down_self).abs() / sum_up_self < 1e-12,
            "Self-contact must produce balanced opposing forces (+Y={sum_up_self:.3e}, -Y={sum_down_self:.3e})"
        );
        // Newton's 3rd law: total resisting force summed across all nodes in the self-contact body is zero.
        let net_res_y: f64 = (0..combined_mesh.node_count())
            .map(|nid| f_res_self[0][3 * nid + 1])
            .sum();
        assert!(
            net_res_y.abs() <= 1e-10 * sum_up_self,
            "Net self-contact resisting force must vanish by Newton's 3rd law, got {net_res_y:.3e}"
        );

        // Two-body control (body 0 = upper slab, body 1 = lower slab)
        let bodies_two = [
            make_runtime(0, "upper", upper_mesh.clone(), j2, steel.density_kg_m3),
            make_runtime(1, "lower", lower_mesh.clone(), j2, steel.density_kg_m3),
        ];
        let dof_two = DynamicDofSystem::build(&bodies_two, None);
        let u_two = vec![
            vec![0.0, overlap_dy, 0.0]
                .into_iter()
                .cycle()
                .take(upper_mesh.node_count() * 3)
                .collect(),
            vec![0.0; lower_mesh.node_count() * 3],
        ];
        let v_two = vec![
            vec![0.0; upper_mesh.node_count() * 3],
            vec![0.0; lower_mesh.node_count() * 3],
        ];

        let mut f_res_one_pass = vec![
            vec![0.0; upper_mesh.node_count() * 3],
            vec![0.0; lower_mesh.node_count() * 3],
        ];
        let pair_one_pass = [ContactPairSpec::DeformablePair {
            body_a: 0,
            body_b: 1,
            friction_coeff: 0.0,
            symmetric: false,
            slave_a_nodes: None,
            slave_b_nodes: None,
            search_distance: Some(0.004),
            max_normal_dot: None,
        }];
        let (forces_one_pass, energy_one_pass) = evaluate_dynamic_contacts(
            &bodies_two,
            &pair_one_pass,
            &u_two,
            &v_two,
            opts.dt_initial_s,
            0.0,
            0.0,
            &opts,
            None,
            &dof_two.dof_maps,
            false,
            0.0,
            &mut f_res_one_pass,
            &mut rows_dummy,
            None,
            None,
        );
        let sum_up_one_pass: f64 = forces_one_pass
            .iter()
            .filter(|cf| cf.normal[1] > 0.5)
            .map(|cf| cf.normal_force_n)
            .sum();

        let mut f_res_sym = vec![
            vec![0.0; upper_mesh.node_count() * 3],
            vec![0.0; lower_mesh.node_count() * 3],
        ];
        let pair_sym = [ContactPairSpec::DeformablePair {
            body_a: 0,
            body_b: 1,
            friction_coeff: 0.0,
            symmetric: true,
            slave_a_nodes: None,
            slave_b_nodes: None,
            search_distance: Some(0.004),
            max_normal_dot: None,
        }];
        let (_, energy_sym) = evaluate_dynamic_contacts(
            &bodies_two,
            &pair_sym,
            &u_two,
            &v_two,
            opts.dt_initial_s,
            0.0,
            0.0,
            &opts,
            None,
            &dof_two.dof_maps,
            false,
            0.0,
            &mut f_res_sym,
            &mut rows_dummy,
            None,
            None,
        );

        let ratio = sum_up_self / sum_up_one_pass;
        assert!(
            (ratio - 0.5).abs() < 1e-12,
            "Self-contact pass_weight must be exactly 0.5 of single-pass weight: ratio={ratio:.12}"
        );
        assert!(
            (energy_self - energy_sym).abs() / energy_sym.max(1e-18) < 1e-12
                && (energy_self - energy_one_pass).abs() / energy_one_pass.max(1e-18) < 1e-12,
            "Self-contact total interface strain energy ({energy_self:.6e}) must match two-body contact ({energy_sym:.6e}, {energy_one_pass:.6e})"
        );
    }

    #[test]
    fn test_p5_t131_gear_clash_converges_with_tooth_stress() {
        use mcp_cad_core::dag::FeatureOp;
        use mcp_cad_core::material::MaterialRegistry;
        use mcp_cad_core::TessellationSettings;
        use mcp_cad_core::part::Part;
        use crate::tetra_mesh::{AccuracyMode, MeshDensity};

        let reg = MaterialRegistry::new();
        let steel = reg.get("steel_high_strength_4140").unwrap().clone();
        let brass = reg.get("brass_c360").unwrap().clone();

        let x_left = -0.022275_f64;
        let x_right = 0.022275_f64;

        let mut p_left = Part::new("gear_clash_left", "Left Gear Z18", steel.clone());
        p_left.dag.add_feature(
            FeatureOp::AddSpurGear {
                module: 0.0022,
                teeth: 18,
                pressure_angle_deg: 20.0,
                face_width: 0.016,
                bore_radius: Some(0.006),
                keyway_width: Some(0.004),
                keyway_depth: Some(0.0018),
                hub_diameter: Some(0.024),
                hub_length: Some(0.006),
                position: Some([x_left, 0.0, 0.0]),
                rotation_deg: None,
            },
            None,
        );
        p_left.tessellate(&TessellationSettings::default()).unwrap();

        let mut p_right = Part::new("gear_clash_right", "Right Gear Z22", brass.clone());
        p_right.dag.add_feature(
            FeatureOp::AddSpurGear {
                module: 0.0022,
                teeth: 22,
                pressure_angle_deg: 20.0,
                face_width: 0.016,
                bore_radius: Some(0.007),
                keyway_width: Some(0.004),
                keyway_depth: Some(0.0018),
                hub_diameter: Some(0.028),
                hub_length: Some(0.006),
                position: Some([x_right, 0.0, 0.0]),
                rotation_deg: Some([0.0, 0.0, 180.0 / 22.0]),
            },
            None,
        );
        p_right.tessellate(&TessellationSettings::default()).unwrap();

        let build_gear_body = |part: &Part, pivot: [f64; 3], omega: f64| -> DynamicBodySpec {
            let dims = part.bounding_box().dimensions();
            let max_dim = dims[0].max(dims[1]).max(dims[2]);
            let min_dim = dims[0].min(dims[1]).min(dims[2]);
            let h_gear = (max_dim / 14.0).min(min_dim / 3.0).max(1e-4);
            let tet_mesh = TetrahedralMesh::from_mesh_with_accuracy(
                &part.mesh,
                MeshDensity::Custom { max_element_size: h_gear },
                AccuracyMode::Standard,
            )
            .unwrap();

            let mut node_radii: Vec<(usize, f64)> = Vec::with_capacity(tet_mesh.node_count());
            let mut r_min = f64::INFINITY;
            let mut r_max = 0.0_f64;
            for node in &tet_mesh.nodes {
                let dx = node.position[0] - pivot[0];
                let dy = node.position[1] - pivot[1];
                let r = (dx * dx + dy * dy).sqrt();
                r_min = r_min.min(r);
                r_max = r_max.max(r);
                node_radii.push((node.id, r));
            }
            let mut edge_sum = 0.0_f64;
            let mut edge_cnt = 0usize;
            for elem in tet_mesh.elements.iter().take(64) {
                let p0 = tet_mesh.nodes[elem.node_indices[0]].position;
                let p1 = tet_mesh.nodes[elem.node_indices[1]].position;
                edge_sum += ((p1[0] - p0[0]).powi(2) + (p1[1] - p0[1]).powi(2) + (p1[2] - p0[2]).powi(2)).sqrt();
                edge_cnt += 1;
            }
            let h_edge = edge_sum / edge_cnt.max(1) as f64;
            let radial_span = (r_max - r_min).max(1e-9);
            let band = (0.35 * h_edge).max(1e-4).min(0.25 * radial_span);
            let r_cut = r_min + band;
            let mut hub_nodes: Vec<usize> = node_radii
                .iter()
                .filter(|&&(_, r)| r <= r_cut)
                .map(|&(id, _)| id)
                .collect();
            if hub_nodes.len() < 4 {
                let r_cut_wide = r_min + 0.35 * radial_span;
                hub_nodes = node_radii
                    .iter()
                    .filter(|&&(_, r)| r <= r_cut_wide)
                    .map(|&(id, _)| id)
                    .collect();
            }
            hub_nodes.sort_unstable();
            hub_nodes.dedup();

            let j2 = J2MaterialParams::from_material(&part.material).unwrap();
            let dmg = DamageMaterialParams::from_material(&part.material).unwrap();
            let hub = DynamicHubCoupling::Revolute {
                name: Some(format!("drive_{}", part.id)),
                pivot,
                axis: [0.0, 0.0, 1.0],
                selector: HubNodeSelector::Nodes(hub_nodes),
                drive: DynamicRevoluteDrive::Motor {
                    target_velocity_rad_s: omega,
                    max_torque_nm: 185.0,
                    velocity_gain_nm_s_per_rad: 0.0,
                    ramp_duration_s: 0.004,
                    limits: None,
                },
            };
            DynamicBodySpec::new(part.id.clone(), tet_mesh, j2, part.material.density_kg_m3)
                .with_gravity([0.0, -9.81, 0.0])
                .with_hub_coupling(hub)
                .with_damage(dmg)
        };

        let omega = 120.0 * 2.0 * std::f64::consts::PI / 60.0;
        let b_left = build_gear_body(&p_left, [x_left, 0.0, 0.0], omega);
        let b_right = build_gear_body(&p_right, [x_right, 0.0, 0.0], omega);

        let avg_edge = |m: &TetrahedralMesh| -> f64 {
            let mut sum = 0.0;
            let mut cnt = 0usize;
            for elem in m.elements.iter().take(64) {
                let p0 = m.nodes[elem.node_indices[0]].position;
                let p1 = m.nodes[elem.node_indices[1]].position;
                sum += ((p1[0] - p0[0]).powi(2) + (p1[1] - p0[1]).powi(2) + (p1[2] - p0[2]).powi(2)).sqrt();
                cnt += 1;
            }
            sum / cnt.max(1) as f64
        };
        let h_min = avg_edge(&b_left.mesh).min(avg_edge(&b_right.mesh));
        eprintln!(
            "[repro] left: {} nodes, {} elems; right: {} nodes, {} elems; h_min={:.4} mm",
            b_left.mesh.node_count(),
            b_left.mesh.element_count(),
            b_right.mesh.node_count(),
            b_right.mesh.element_count(),
            h_min * 1e3
        );

        let pairs = [ContactPairSpec::DeformablePair {
            body_a: 0,
            body_b: 1,
            friction_coeff: 0.2,
            symmetric: true,
            slave_a_nodes: None,
            slave_b_nodes: None,
            search_distance: Some(h_min.clamp(1e-3, 1e-2)),
            max_normal_dot: Some(0.25),
        }];
        let opts = HhtOptions {
            alpha: -0.05,
            total_time_s: 0.05,
            dt_initial_s: 2e-3,
            dt_min_s: 1e-6,
            dt_max_s: 1e-2,
            force_tolerance: 5e-5,
            output_interval_s: 1.0 / 600.0,
            max_frames: 60,
            enable_plasticity: true,
            enable_fracture: true,
            ..HhtOptions::default()
        };

        let report = solve_dynamic_hht_coupled(
            vec![b_left, b_right],
            &pairs,
            opts,
            None::<fn(DynamicProgressUpdate)>,
            None,
        )
        .expect("gear clash HHT solve failed");
        assert!(report.frames.len() >= 2);
        let ee0 = report.frames[0].energy.elastic_j;
        assert!(
            ee0 < 0.05,
            "Frame 0 elastic energy must be near zero (< 0.05 J), got {ee0:.4} J"
        );
        let last_frame = report.frames.last().unwrap();
        let mut peak_vm_mpa = 0.0_f64;
        for (idx, body_frame) in last_frame.bodies.iter().enumerate() {
            peak_vm_mpa = peak_vm_mpa.max(body_frame.max_von_mises_pa * 1e-6);
            let n = body_frame.deformed_positions.len().max(1) as f64;
            let cx: f64 = body_frame.deformed_positions.iter().map(|p| p[0]).sum::<f64>() / n;
            let cy: f64 = body_frame.deformed_positions.iter().map(|p| p[1]).sum::<f64>() / n;
            let expected_x = if idx == 0 { x_left } else { x_right };
            let drift_m = ((cx - expected_x).powi(2) + cy.powi(2)).sqrt();
            assert!(
                drift_m < 0.004,
                "Gear {} drifted {:.2} mm away from shaft center",
                body_frame.part_id,
                drift_m * 1000.0
            );
        }
        assert!(
            peak_vm_mpa > 80.0,
            "Counter-clashing gears must develop substantial tooth contact stress, got {peak_vm_mpa:.2} MPa"
        );
        eprintln!(
            "[p5_t131] OK! elapsed={:.1}ms, steps={}, iters={}, bisections={}, min_dt={:.3e}, peak_vm={:.1}MPa, eroded={}",
            report.elapsed_ms,
            report.total_steps,
            report.total_newton_iterations,
            report.total_bisections,
            report.min_dt_used_s,
            peak_vm_mpa,
            report.total_eroded_elements
        );
    }
}

# this file defines a symmetric full-car model with A-arm suspension
# it assumes no longitudinal slip of the tire
# inputs are the lateral force at each tire LF Tire Y, etc
# the road vertical location at each tire, LF Tire z, and the vertical road force LF Tire Z
# a linear vertical tire is used, but the additional force input allows modelling of lift-off by adding a lifting force to cencel the non-physcial tension from the linear model
# the drive moments on the front and rear differentials, Front axle torque, Rear axle torque
# the brake torque at each wheel LF_Brake etc
# and the aero drag Xa

# it incorporates a linear lateral tire model, or 
# to use a non-linear tire, set cornering stiffness cfy and cry to zero, and
# use the outputs slip angle and normal force α_lf, Z_lf, etc to compute a non-linear lateral force
# steer angle δ_f is defined as an input but the actual steering motion is not modelled
# steer input is used to compute the tire sliip angle and understeer angle
# and to record the value used in the non-linear tire for plotting later
#
# model is suitable for steady state linear and modal analysis
# or ride quality
# or constant speed lateral manuevers
# or straight line longitudinal acceleration
# lack of coupled tire model means it is not suitable for combined lateral-longitudinal modeling


# define a structure to hold the suspension geometry data
mutable struct susp
    r::Float64 # wheel radius
    ubj::Vector{Float64} # upper ball joint
    lbj::Vector{Float64} # lower ball joint
    uaapf::Vector{Float64} # upper a-arm pivot, front
    uaapr::Vector{Float64} # upper a-arm pivot, rear
    laapf::Vector{Float64} # lower a-arm pivot, front
    laapr::Vector{Float64} # lower a-arm pivot, rear
    itre::Vector{Float64} # inner tie rod end
    otre::Vector{Float64} # outer tie rod end
    sle::Vector{Float64} # spring lower end
    sue::Vector{Float64} # spring upper end
end
# define a constructor for the susp structure that adds keyword arguments
susp(; r, ubj, lbj, uaapf, uaapr, laapf, laapr, itre, otre, sle, sue) =
    susp(r, ubj, lbj, uaapf, uaapr, laapf, laapr, itre, otre, sle, sue)

# define a structure to hold all vehicle parameters
mutable struct list
    u::Float64 # speed
    m::Float64 # mass
    a::Float64 # wheelbase, front
    b::Float64
    tf::Float64 # track width, front
    tr::Float64
    hG::Float64 # mass centre height
    Ix::Float64 # moments of inertia
    Iy::Float64
    Iz::Float64
    kf::Float64 # suspension stiffness, front
    kr::Float64
    cf::Float64 # suspension damping, front
    cr::Float64
    krf::Float64 # anti-roll stiffness, front
    krr::Float64
    muf::Float64 # unsprung mass, front
    mur::Float64
    cfy::Float64 # cornering stiffness, front
    cry::Float64
    kt::Float64 # tire vertical stiffness
    Iw::Float64 # wheel inertia
end
# define a constructor for the list structure that adds keyword arguments
list(; u, m, a, b, tf, tr, hG, Ix, Iy, Iz, kf, kr, cf, cr, krf, krr, muf, mur, cfy, cry, kt, Iw) =
    list(u, m, a, b, tf, tr, hG, Ix, Iy, Iz, kf, kr, cf, cr, krf, krr, muf, mur, cfy, cry, kt, Iw)

function input_full_car_a_arm_diff(; params::list, front::susp, rear::susp)

    (; u, m, a, b, tf, tr, hG, Ix, Iy, Iz, kf, kr, cf, cr, krf, krr, muf, mur, cfy, cry, kt, Iw) = params

    the_system = mbd_system("Full Car Model with A-arms and differentials")

    item = body("Chassis")
    item.mass = m
    item.moments_of_inertia = [Ix, Iy, Iz]
    item.location = [0, 0, hG]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)
    add_item!(weight(item), the_system)

    # Drivetrain
    item = body("Front differential")
    item.location = [a, 0, r]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = body("Front diff gear")
    item.location = [a, 0, r]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = rigid_point("Front diff bearing")
    item.body[1] = "Front differential"
    item.body[2] = "Chassis"
    item.location = [a, 0, r]
    item.forces = 3
    item.moments = 2
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = rigid_point("Front diff gear bearing")
    item.body[1] = "Front diff gear"
    item.body[2] = "Front differential"
    item.location = [a + 0.1, 0, r]
    item.forces = 3
    item.moments = 2
    item.axis = [1, 0, 0]
    add_item!(item, the_system)

    item = actuator("Front axle torque")
    item.body[1] = "Front differential"
    item.body[2] = "Chassis"
    item.location[1] = [a, 0, r]
    item.location[2] = [a, -0.1, r]
    item.twist = 1
    item.units = "N*m"
    add_item!(item, the_system)

    item = sensor("Front axle speed")
    item.body[1] = "Front differential"
    item.body[2] = "Chassis"
    item.location[1] = [a, 0, r]
    item.location[2] = [a, -0.1, r]
    item.twist = 1
    item.order = 2
    item.units = "rad/s"
    add_item!(item, the_system)

    item = body("Rear differential")
    item.location = [-b, 0, r]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = body("Rear diff gear")
    item.location = [-b, 0, r]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = rigid_point("Rear diff bearing")
    item.body[1] = "Rear differential"
    item.body[2] = "Chassis"
    item.location = [-b, 0, r]
    item.forces = 3
    item.moments = 2
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = rigid_point("Rear diff gear bearing")
    item.body[1] = "Rear diff gear"
    item.body[2] = "Rear differential"
    item.location = [-b + 0.1, 0, r]
    item.forces = 3
    item.moments = 2
    item.axis = [1, 0, 0]
    add_item!(item, the_system)

    item = actuator("Rear axle torque")
    item.body[1] = "Rear differential"
    item.body[2] = "Chassis"
    item.location[1] = [-b, 0, r]
    item.location[2] = [-b, -0.1, r]
    item.twist = 1
    item.units = "N*m"
    add_item!(item, the_system)

    item = sensor("Rear axle speed")
    item.body[1] = "Rear differential"
    item.body[2] = "Chassis"
    item.location[1] = [-b, 0, r]
    item.location[2] = [-b, -0.1, r]
    item.twist = 1
    item.order = 2
    item.units = "rad/s"
    add_item!(item, the_system)

    # Suspension

    item = body("LF Wheel+hub")
    item.moments_of_inertia = [0, Iw, 0]
    item.location = [a, tf / 2, r]
    item.velocity = [u, 0, 0]
    item.angular_velocity = [0, u / r, 0]
    add_item!(item, the_system)

    item = body("LF Upright")
    item.mass = muf
    item.location = [a, tf / 2 - 0.1, r]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)
    add_item!(weight(item), the_system)

    item = rigid_point("LF Wheel bearing")
    item.body[1] = "LF Wheel+hub"
    item.body[2] = "LF Upright"
    item.location = [a, tf / 2, r]
    item.forces = 3
    item.moments = 2
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = flex_point("LF Tire Z")
    item.body[1] = "LF Wheel+hub"
    item.body[2] = "ground"
    item.location = [a, tf / 2, 0]
    item.stiffness = [kt, 0]
    item.forces = 1
    item.moments = 0
    item.axis = [0, 0, 1]
    item.rolling_axis = [0, 1, 0]
    add_item!(item, the_system)

    if u > 0
        item = flex_point("LF Tire")
        item.body[1] = "LF Wheel+hub"
        item.body[2] = "ground"
        item.location = [a, tf / 2, 0]
        item.damping = [cfy / u, 0]
        item.forces = 1
        item.moments = 0
        item.axis = [0, 1, 0]
        item.frame = 0
        add_item!(item, the_system)

        item = sensor("LF Tire α")
        item.body[1] = "LF Wheel+hub"
        item.body[2] = "ground"
        item.location[1] = [a, tf / 2, 0]
        item.location[2] = [a, tf / 2 - 0.1, 0]
        item.frame = 0
        item.order = 2
        item.gain = 1 / u
        item.units = "rad"
        item.actuator = "δ_f"
        item.actuator_gain = -π / 180 # input is in degrees, convert to radians
        add_item!(item, the_system)
    end

    item = rigid_point("LF Tire")
    item.body[1] = "LF Wheel+hub"
    item.body[2] = "ground"
    item.location = [a, tf / 2, 0]
    item.forces = 1
    item.moments = 0
    item.axis = [1, 0, 0]
    add_item!(item, the_system)

    item = link("LF Tie-rod")
    item.body[1] = "Chassis"
    item.body[2] = "LF Upright"
    item.location[1] = front.itre + [a, tf / 2, 0]
    item.location[2] = front.otre + [a, tf / 2, 0]
    add_item!(item, the_system)

    item = link("LF Upper A-arm, front leg")
    item.body[1] = "Chassis"
    item.body[2] = "LF Upright"
    item.location[1] = front.uaapf + [a, tf / 2, 0]
    item.location[2] = front.ubj + [a, tf / 2, 0]
    add_item!(item, the_system)

    item = link("LF Upper A-arm, rear leg")
    item.body[1] = "Chassis"
    item.body[2] = "LF Upright"
    item.location[1] = front.uaapr + [a, tf / 2, 0]
    item.location[2] = front.ubj + [a, tf / 2, 0]
    add_item!(item, the_system)

    item = body("LF Lower A-arm")
    item.location = (front.lbj + front.laapr + front.laapf) / 3 + [a, tf / 2, 0]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = rigid_point("LF Lower ball joint")
    item.body[1] = "LF Lower A-arm"
    item.body[2] = "LF Upright"
    item.location = front.lbj + [a, tf / 2, 0]
    item.forces = 3
    item.moments = 0
    add_item!(item, the_system)

    item = rigid_point("LF Lower A-arm pivot, front leg")
    item.body[1] = "Chassis"
    item.body[2] = "LF Lower A-arm"
    item.location = front.laapf + [a, tf / 2, 0]
    item.forces = 3
    item.moments = 0
    add_item!(item, the_system)

    item = rigid_point("LF Lower A-arm pivot, rear leg")
    item.body[1] = "Chassis"
    item.body[2] = "LF Lower A-arm"
    item.location = front.laapr + [a, tf / 2, 0]
    item.forces = 2
    item.moments = 0
    item.axis = [1, 0, 0]
    add_item!(item, the_system)

    item = body("LF Anti-roll arm")
    item.location = [a - 0.25, 0.5, front.sle[3] - 0.05]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = rigid_point("LF Anti-roll arm pivot")
    item.body[1] = "Chassis"
    item.body[2] = "LF Anti-roll arm"
    item.location = [a - 0.25, 0.5, front.sle[3] - 0.05]
    item.forces = 3
    item.moments = 2
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = link("LF Drop link")
    item.body[1] = "LF Lower A-arm"
    item.body[2] = "LF Anti-roll arm"
    item.location[1] = front.sle + [a, tf / 2, 0]
    item.location[2] = front.sle + [0, 0, -0.05] + [a, tf / 2, 0]
    add_item!(item, the_system)

    item = spring("LF Suspension spring")
    item.body[1] = "LF Lower A-arm"
    item.body[2] = "Chassis"
    item.location[1] = front.sle + [a, tf / 2, 0]
    item.location[2] = front.sue + [a, tf / 2, 0]
    item.stiffness = kf
    item.damping = cf
    add_item!(item, the_system)

    item = spring("Front Anti-roll bar")
    item.body[1] = "LF Anti-roll arm"
    item.body[2] = "RF Anti-roll arm"
    item.location[1] = [a - 0.25, 0.45, front.sle[3] - 0.05]
    item.location[2] = item.location[1] .* [1, -1, 1]
    item.stiffness = krf
    item.twist = 1
    add_item!(item, the_system)

    item = actuator("LF Tire Y")
    item.body[1] = "LF Wheel+hub"
    item.body[2] = "ground"
    item.location[1] = [a, tf / 2, 0]
    item.location[2] = [a, tf / 2 - 0.1, 0]
    item.units = "N"
    add_item!(item, the_system)

    item = actuator("LF Tire Z")
    item.body[1] = "LF Wheel+hub"
    item.body[2] = "ground"
    item.location[1] = [a, tf / 2, 0]
    item.location[2] = [a, tf / 2, -0.1]
    item.units = "N"
    add_item!(item, the_system)

    item = actuator("LF Brake")
    item.body[1] = "LF Wheel+hub"
    item.body[2] = "LF Upright"
    item.location[1] = [a, tf / 2, r]
    item.location[2] = [a, tf / 2 + 0.1, r]
    item.twist = 1
    item.units = "N*m"
    add_item!(item, the_system)

    item = actuator("LF Tire z")
    item.body[1] = "LF Wheel+hub"
    item.body[2] = "ground"
    item.location[1] = [a, tf / 2, 0]
    item.location[2] = [a, tf / 2, -0.1]
    item.gain = kt
    item.units = "m"
    add_item!(item, the_system)

    item = sensor("LF Tire Z")
    item.body[1] = "LF Wheel+hub"
    item.body[2] = "ground"
    item.location[1] = [a, tf / 2, 0]
    item.location[2] = [a, tf / 2, -0.1]
    item.gain = kt
    item.actuator = "LF Tire z"
    item.actuator_gain = -kt
    item.units = "N"
    add_item!(item, the_system)

    item = sensor("LF Camber")
    item.body[1] = "LF Wheel+hub"
    item.body[2] = "ground"
    item.location[1] = [a, tf / 2, r]
    item.location[2] = [a - 0.1, tf / 2, r]
    item.twist = 1
    item.units = "rad"
    add_item!(item, the_system)

    item = sensor("LF Roll steer")
    item.body[1] = "LF Wheel+hub"
    item.body[2] = "Chassis"
    item.location[1] = [a, tf / 2, r]
    item.location[2] = [a, tf / 2, r - 0.1]
    item.twist = 1
    item.units = "rad"
    add_item!(item, the_system)

    item = body("LF Axle")
    item.location = [a, tf / 4, r]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = body("LF Stub axle")
    item.location = [a, 0.1, r]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = rigid_point("LF CV joint")
    item.body[1] = "LF Axle"
    item.body[2] = "LF Wheel+hub"
    item.location = [a, tf / 2 - 0.1, r]
    item.forces = 3
    item.moments = 1
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = rigid_point("LF Plunge joint")
    item.body[1] = "LF Axle"
    item.body[2] = "LF Stub axle"
    item.location = [a, 0.1, r]
    item.forces = 2
    item.moments = 1
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = rigid_point("LF Axle bearing")
    item.body[1] = "LF Stub axle"
    item.body[2] = "Front differential"
    item.location = [a, 0.1, r]
    item.forces = 3
    item.moments = 2
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = rigid_point("LF Diff gear")
    item.body[1] = "LF Stub axle"
    item.body[2] = "Front diff gear"
    item.location = [a + 0.1, 0.1, r]
    item.forces = 1
    item.moments = 0
    item.axis = [0, 0, 1]
    add_item!(item, the_system)

    # Rear

    item = body("LR Wheel+hub")
    item.moments_of_inertia = [0, Iw, 0]
    item.location = [-b, tr / 2, r]
    item.velocity = [u, 0, 0]
    item.angular_velocity = [0, u / r, 0]
    add_item!(item, the_system)

    item = body("LR Upright")
    item.mass = mur
    item.location = [-b, tr / 2 - 0.1, r]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)
    add_item!(weight(item), the_system)

    item = rigid_point("LR Wheel bearing")
    item.body[1] = "LR Wheel+hub"
    item.body[2] = "LR Upright"
    item.location = [-b, tr / 2, r]
    item.forces = 3
    item.moments = 2
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = flex_point("LR Tire Z")
    item.body[1] = "LR Wheel+hub"
    item.body[2] = "ground"
    item.location = [-b, tr / 2, 0]
    item.stiffness = [kt, 0]
    item.forces = 1
    item.moments = 0
    item.axis = [0, 0, 1]
    item.rolling_axis = [0, 1, 0]
    add_item!(item, the_system)

    if u > 0
        item = flex_point("LR Tire")
        item.body[1] = "LR Wheel+hub"
        item.body[2] = "ground"
        item.location = [-b, tr / 2, 0]
        item.damping = [cry / u, 0]
        item.forces = 1
        item.moments = 0
        item.axis = [0, 1, 0]
        item.frame = 0
        add_item!(item, the_system)

        item = sensor("LR Tire α")
        item.body[1] = "LR Wheel+hub"
        item.body[2] = "ground"
        item.location[1] = [-b, tr / 2, 0]
        item.location[2] = [-b, tr / 2 - 0.1, 0]
        item.frame = 0
        item.order = 2
        item.gain = 1 / u
        item.units = "rad"
        add_item!(item, the_system)
    end

    item = rigid_point("LR Tire")
    item.body[1] = "LR Wheel+hub"
    item.body[2] = "ground"
    item.location = [-b, tr / 2, 0]
    item.forces = 1
    item.moments = 0
    item.axis = [1, 0, 0]
    add_item!(item, the_system)

    item = link("LR Tie-rod")
    item.body[1] = "Chassis"
    item.body[2] = "LR Upright"
    item.location[1] = rear.itre + [-b, tr / 2, 0]
    item.location[2] = rear.otre + [-b, tr / 2, 0]
    add_item!(item, the_system)

    item = link("LR Upper A-arm, front leg")
    item.body[1] = "Chassis"
    item.body[2] = "LR Upright"
    item.location[1] = rear.uaapf + [-b, tr / 2, 0]
    item.location[2] = rear.ubj + [-b, tr / 2, 0]
    add_item!(item, the_system)

    item = link("LR Upper A-arm, rear leg")
    item.body[1] = "Chassis"
    item.body[2] = "LR Upright"
    item.location[1] = rear.uaapr + [-b, tr / 2, 0]
    item.location[2] = rear.ubj + [-b, tr / 2, 0]
    add_item!(item, the_system)

    item = body("LR Lower A-arm")
    item.location = (rear.lbj + rear.laapr + rear.laapf) / 3 + [-b, tr / 2, 0]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = rigid_point("LR Lower ball joint")
    item.body[1] = "LR Lower A-arm"
    item.body[2] = "LR Upright"
    item.location = rear.lbj + [-b, tr / 2, 0]
    item.forces = 3
    item.moments = 0
    add_item!(item, the_system)

    item = rigid_point("LR Lower A-arm pivot, front leg")
    item.body[1] = "Chassis"
    item.body[2] = "LR Lower A-arm"
    item.location = rear.laapf + [-b, tr / 2, 0]
    item.forces = 3
    item.moments = 0
    add_item!(item, the_system)

    item = rigid_point("LR Lower A-arm pivot, rear leg")
    item.body[1] = "Chassis"
    item.body[2] = "LR Lower A-arm"
    item.location = rear.laapr + [-b, tr / 2, 0]
    item.forces = 2
    item.moments = 0
    item.axis = [1, 0, 0]
    add_item!(item, the_system)

    item = body("LR Anti-roll arm")
    item.location = [-b + 0.25, 0.5, rear.sle[3] - 0.05]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = rigid_point("LR Anti-roll arm pivot")
    item.body[1] = "Chassis"
    item.body[2] = "LR Anti-roll arm"
    item.location = [-b + 0.25, 0.5, rear.sle[3] - 0.05]
    item.forces = 3
    item.moments = 2
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = link("LR Drop link")
    item.body[1] = "LR Lower A-arm"
    item.body[2] = "LR Anti-roll arm"
    item.location[1] = rear.sle + [-b, tr / 2, 0]
    item.location[2] = rear.sle + [0, 0, -0.05] + [-b, tr / 2, 0]
    add_item!(item, the_system)

    item = spring("LR Suspension spring")
    item.body[1] = "LR Lower A-arm"
    item.body[2] = "Chassis"
    item.location[1] = rear.sle + [-b, tr / 2, 0]
    item.location[2] = rear.sue + [-b, tr / 2, 0]
    item.stiffness = kr
    item.damping = cr
    add_item!(item, the_system)

    item = spring("Rear anti-roll bar")
    item.body[1] = "LR Anti-roll arm"
    item.body[2] = "RR Anti-roll arm"
    item.location[1] = [-b + 0.25, 0.45, rear.sle[3] - 0.05]
    item.location[2] = item.location[1] .* [1, -1, 1]
    item.stiffness = krr
    item.twist = 1
    add_item!(item, the_system)

    item = actuator("LR Tire Y")
    item.body[1] = "LR Wheel+hub"
    item.body[2] = "ground"
    item.location[1] = [-b, tr / 2, 0]
    item.location[2] = [-b, tr / 2 - 0.1, 0]
    item.units = "N"
    add_item!(item, the_system)

    item = actuator("LR Tire Z")
    item.body[1] = "LR Wheel+hub"
    item.body[2] = "ground"
    item.location[1] = [-b, tr / 2, 0]
    item.location[2] = [-b, tr / 2, -0.1]
    item.units = "N"
    add_item!(item, the_system)

    item = actuator("LR brake")
    item.body[1] = "LR Wheel+hub"
    item.body[2] = "LR Upright"
    item.location[1] = [-b, tr / 2, r]
    item.location[2] = [-b, tr / 2 + 0.1, r]
    item.twist = 1
    item.units = "N*m"
    add_item!(item, the_system)

    item = actuator("LR Tire z")
    item.body[1] = "LR Wheel+hub"
    item.body[2] = "ground"
    item.location[1] = [-b, tr / 2, 0]
    item.location[2] = [-b, tr / 2, -0.1]
    item.gain = kt
    item.units = "m"
    add_item!(item, the_system)

    item = sensor("LR Tire Z")
    item.body[1] = "LR Wheel+hub"
    item.body[2] = "ground"
    item.location[1] = [-b, tr / 2, 0]
    item.location[2] = [-b, tr / 2, -0.1]
    item.gain = kt
    item.actuator = "LR Tire z"
    item.actuator_gain = -kt
    item.units = "N"
    add_item!(item, the_system)

    item = sensor("LR Camber")
    item.body[1] = "LR Wheel+hub"
    item.body[2] = "ground"
    item.location[1] = [-b, tr / 2, r]
    item.location[2] = [-b - 0.1, tr / 2, r]
    item.twist = 1
    item.units = "rad"
    add_item!(item, the_system)

    item = sensor("LR Roll steer")
    item.body[1] = "LR Wheel+hub"
    item.body[2] = "Chassis"
    item.location[1] = [-b, tr / 2, r]
    item.location[2] = [-b, tr / 2, r - 0.1]
    item.twist = 1
    item.units = "rad"
    add_item!(item, the_system)

    item = body("LR Axle")
    item.location = [-b, tr / 4, r]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = body("LR Stub axle")
    item.location = [-b, 0.1, r]
    item.velocity = [u, 0, 0]
    add_item!(item, the_system)

    item = rigid_point("LR CV joint")
    item.body[1] = "LR Axle"
    item.body[2] = "LR Wheel+hub"
    item.location = [-b, tr / 2 - 0.1, r]
    item.forces = 3
    item.moments = 1
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = rigid_point("LR Plunge joint")
    item.body[1] = "LR Axle"
    item.body[2] = "LR Stub axle"
    item.location = [-b, 0.1, r]
    item.forces = 2
    item.moments = 1
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = rigid_point("LR Axle bearing")
    item.body[1] = "LR Stub axle"
    item.body[2] = "Rear differential"
    item.location = [-b, 0.1, r]
    item.forces = 3
    item.moments = 2
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    item = rigid_point("LR Diff gear")
    item.body[1] = "LR Stub axle"
    item.body[2] = "Rear diff gear"
    item.location = [-b + 0.1, 0.1, r]
    item.forces = 1
    item.moments = 0
    item.axis = [0, 0, 1]
    add_item!(item, the_system)

    # reflect all LF or LR items in y axis
    mirror!(the_system)

    item = sensor("u")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [-0.1, 0, hG]
    item.order = 2
    item.frame = 0
    item.units = "m/s"
    item.desc = "Longitudinal speed"
    add_item!(item, the_system)

    item = sensor("v")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [0, -0.1, hG]
    item.order = 2
    item.frame = 0
    item.units = "m/s"
    item.desc = "Lateral speed"
    add_item!(item, the_system)

    item = sensor("w")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [0, 0, hG - 0.1]
    item.order = 2
    item.frame = 0
    item.units = "m/s"
    item.desc = "Vertical speed"
    add_item!(item, the_system)

    item = sensor("p")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [-0.1, 0, hG]
    item.twist = 1
    item.order = 2
    item.gain = 180 / π # radian to degree
    item.units = "°/s"
    item.desc = "Roll rate"
    add_item!(item, the_system)

    item = sensor("q")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [0, -0.1, hG]
    item.twist = 1
    item.order = 2
    item.gain =  180 / π # radian to degree
    item.units = "°/s"
    item.desc = "Pitch rate"
    add_item!(item, the_system)

    item = sensor("r")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [0, 0, hG - 0.1]
    item.twist = 1
    item.order = 2
    item.gain = 180 / π # radian to degree
    item.units = "°/s"
    item.desc = "Yaw rate"
    add_item!(item, the_system)

    item = sensor("x")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [-0.1, 0, hG]
    item.units = "m"
    item.desc = "Longitudinal position"
    add_item!(item, the_system)

    item = sensor("y")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [0, -0.1, hG]
    item.units = "m"
    item.desc = "Lateral position"
    add_item!(item, the_system)

    item = sensor("z")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [0, 0, hG - 0.1]
    item.units = "m"
    item.desc = "Vertical position"
    add_item!(item, the_system)

    item = sensor("ϕ")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [-0.1, 0, hG]
    item.twist = 1
    item.gain = 180 / π # radian to degree
    item.units = "°"
    item.desc = "Roll angle"
    add_item!(item, the_system)

    item = sensor("θ")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [0, -0.1, hG]
    item.twist = 1
    item.gain = 180 / π # radian to degree
    item.units = "°"
    item.desc = "Pitch angle"
    add_item!(item, the_system)

    item = sensor("ψ")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [0, 0, hG - 0.1]
    item.twist = 1
    item.gain = 180 / π # radian to degree
    item.units = "°"
    item.desc = "Yaw angle"
    add_item!(item, the_system)

    item = sensor("a_z_P")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [a / 2, 0, hG]
    item.location[2] = [a / 2, 0, hG - 0.1]
    item.order = 3
    item.units = "m/s^2"
    item.desc = "Passenger vertical acceleration"
    add_item!(item, the_system)

    # measure the body slip angle
    item = sensor("β")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, 0]
    item.location[2] = [0, 0.1, 0]
    item.order = 2 # velocity
    item.frame = 0 # local frame
    item.gain = 180 / π / u # radian to degree
    item.units = "°"
    item.desc = "Body slip angle"
    add_item!(item, the_system)

    # measure the understeer angle
    item = sensor("α_u")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, 0]
    item.location[2] = [0, 0, 0.1]
    item.twist = 1 # angular
    item.order = 2 # velocity
    item.frame = 0 # local frame
    item.gain = -(a + b) * 180 / π / u   # radian to degree
    item.actuator = "δ_f"
    item.actuator_gain = 1 # input is in degrees
    item.units = "°"
    item.desc = "Understeer angle"
    add_item!(item, the_system)

    item = actuator("Xa")
    item.body[1] = "Chassis"
    item.body[2] = "ground"
    item.location[1] = [0, 0, hG]
    item.location[2] = [0.1, 0, hG]
    item.units = "N"
    item.desc = "Aerodynamic drag force"
    add_item!(item, the_system)

    # dummy actuator for steering input to be used in the slip and understeer angle sensors
    item = actuator("δ_f")
    item.body[1] = "Chassis"
    item.body[2] = "Chassis"
    item.location[1] = [0, 0, hG]
    item.location[2] = [0.1, 0, hG]
    item.units = "°"
    item.desc = "Steering input"
    add_item!(item, the_system)

    the_system

end

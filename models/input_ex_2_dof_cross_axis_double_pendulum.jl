function input_ex_2_dof_cross_axis_double_pendulum(; m=1.0, l=1.0, m_d=1.0, r=0.25*l, ω=0)

    # A double pendulum with perpendicular axes, with a twist - each body also carries a flywheel that spins around an axis aligned with its length.  At zero flywheel speed, the two modes are the rotations around the two axes, decoupled.  As the speed of the flywheel is increased, the coupling is increased. Even though the frequencies are changed very little by the flywheel speed, the two motions are increasingly driven by each other, but remain 90 degrees out of phase, i.e., the max displacement of one rod occurs at the max velocity of the other.

    # Define the cross-axis double pendulum system
    the_system = mbd_system("Cross-Axis Double Pendulum")

    # Add the first pendulum body
    # Starts at origin, extends along -Z
    item = thin_rod("pendulum1", [[0, 0, 0], [0, 0, -l]], m; draw=true)
    add_item!(item, the_system)
    add_item!(weight(item), the_system)

    # Add the second pendulum body
    # Starts at the end of the first pendulum, extends further along -Z
    item = thin_rod("pendulum2", [[0, 0, -l], [0, 0, -2l]], m; draw=true)
    add_item!(item, the_system)
    add_item!(weight(item), the_system)

    # Add the flywheels
    item = body("disk1")
    item.mass = m_d
    item.location = [0, 0, -0.5*l]
    item.moments_of_inertia = m_d*r^2*[0.5, 0.5, 1.0]
    item.angular_velocity = [0, 0, ω]
    add_item!(item, the_system)
    add_item!(weight(item), the_system)


    item = body("disk2")
    item.mass = m_d
    item.location = [0, 0, -1.5*l]
    item.moments_of_inertia = m_d*r^2*[0.5, 0.5, 1.0]
    item.angular_velocity = [0, 0, ω]
    add_item!(item, the_system)
    add_item!(weight(item), the_system)

    # The joints here are a little weird, we couple all three motions, because the angular "spin" velocity that we linearize around occurs relative to the reference frame, and is restricted to axisymmetric (i.e. "balanced") bdoes.  This joint links both reference frames (the link and the flywheel) together.
    item = rigid_point("joint3")
    item.body[1] = "pendulum1"
    item.body[2] = "disk1"
    item.location = [0, 0, -0.5*l]
    item.forces = 3
    item.moments = 3
    item.axis = [0, 0, 1]
    add_item!(item, the_system)


    item = rigid_point("joint4")
    item.body[1] = "pendulum2"
    item.body[2] = "disk2"
    item.location = [0, 0, -1.5*l]
    item.forces = 3
    item.moments = 3
    item.axis = [0, 0, 1]
    add_item!(item, the_system)

    # Joint 1: Pivots about the Y-axis at the origin
    item = rigid_point("joint1")
    item.body[1] = "pendulum1"
    item.body[2] = "ground"
    item.location = [0, 0, 0]
    item.forces = 3
    item.moments = 2
    item.axis = [0, 1, 0]
    add_item!(item, the_system)

    # Joint 2: Pivots about the X-axis at the end of the first pendulum
    item = rigid_point("joint2")
    item.body[1] = "pendulum2"
    item.body[2] = "pendulum1"
    item.location = [0, 0, -l]
    item.axis = [1, 0, 0]
    item.forces = 3
    item.moments = 2
    add_item!(item, the_system)

    # Actuator for Joint 1 (torque about Y)
    item = actuator("M1")
    item.body[1] = "pendulum1"
    item.body[2] = "ground"
    item.location[1] = [0, 0, 0]
    item.location[2] = [0, -0.1, 0]
    item.twist = true
    item.units = "N*m"
    add_item!(item, the_system)

    # Actuator for Joint 2 (torque about X)
    item = actuator("M2")
    item.body[1] = "pendulum2"
    item.body[2] = "pendulum1"
    item.location[1] = [0, 0, -l]
    item.location[2] = [-0.1, 0, -l]
    item.twist = true
    item.units = "N*m"
    add_item!(item, the_system)

    # Sensors
    item = sensor("theta_1")
    item.body[1] = "pendulum1"
    item.body[2] = "ground"
    item.location[1] = [0, 0, 0]
    item.location[2] = [0, -0.1, 0]
    item.twist = true
    item.units = "rad"
    add_item!(item, the_system)

    item = sensor("theta_2")
    item.body[1] = "pendulum2"
    item.body[2] = "pendulum1"
    item.location[1] = [0, 0, -l]
    item.location[2] = [-0.1, 0, -l]
    item.twist = true
    item.units = "rad"
    add_item!(item, the_system)

    the_system

end

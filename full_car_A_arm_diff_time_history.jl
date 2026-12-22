using EoM, EoM_X3D
using DataInterpolations
using Dates
using Plots
plotlyjs()

using DelimitedFiles

#format = :screen
format = :html

include(joinpath("models", "input_ex_full_car_A_arm_diff.jl"))

r = 0.315

rpm = π / 30

function main()

    # set the parameters that can't be adjusted by the student
    m = 1565
    a = 2.63 * (1 - fwf)
    b = 2.63 * fwf
    tf = 1.8
    tr = 1.8
    hG = 0.57
    Ix = 818 # moments of inertia
    Iy = 3267
    Iz = 3508
    muf = 50 # unsprung mass, front
    mur = 50
    kt = 180000 # tire vertical stiffness
    Iw = 1.75
    # because we are using a nonlinear model of the tire, we have to set the cornering stiffness of the linear tire model to zero
    cfy = 0
    cry = 0


    u = 22.4 # forward speed in m/s (50 mph)
    t1 = 0
    t2 = 7

    params = list(; u, m, a, b, tf, tr, hG, Ix, Iy, Iz, kf, kr, cf, cr, krf, krr, muf, mur, cfy, cry, kt, Iw)

    # build system description with no cornering stiffnesses because will use a nonlinear tire model
    system = input_full_car_a_arm_diff(; params, front, rear) # make sure to include all parameters you want to change here
    sensors_animate!(system)
    output = run_eom!(system)
    result = analyze(output; bode=:skip, impulse=:skip, ss=:skip)

    # get static tire normal loads (kN)
    Z0 = [system.flex_points_name[i].preload[1] for i in ["LF Tire Z", "LR Tire Z", "RF Tire Z", "RR Tire Z"]]

    # find the output indices for tire normal loads and slip angles
    Zidx = [system.sidx[i] for i in ["LF Tire Z", "LR Tire Z", "RF Tire Z", "RR Tire Z"]]
    αidx = [system.sidx[i] for i in ["LF Tire α", "LR Tire α", "RF Tire α", "RR Tire α"]]

    # find the input indices for tire lateral loads and bumps
    Yidx = [system.aidx[i] for i in ["LF Tire Y", "LR Tire Y", "RF Tire Y", "RR Tire Y"]]
    uuidx = [system.aidx[i] for i in ["LF Tire z", "LR Tire z", "RF Tire z", "RR Tire z"]]
    δidx = system.aidx["δ_f"]

    # compute applied tire force
    function u_vec1(x, t, mode, gain=1.0)

       # get slip angles from sensors, subtract steer on front, correct for units
        if mode == :sweep
            str = t / 4
        elseif mode == :dlc
            str = gain * steer(t)
        end

        uu = zeros(length(system.actuators))
        uu[δidx] = str
 
        # this is a tricky bit
        # technically we have y = Cx + Du, but we also want u = u(y)
        # y gives us the slip angles and normal loads, which we need to compute the tire forces
        # u also holds the steering that we need to compute the slip angles
        # but slip anlges don't depend immediately on tire forces
        # so we can set the steer angle input, measure the slip angles and normal loads
        # then compute the tire forces, then return the tire forces as the rest of the input vector

        y = result.ss_eqns.C * x + result.ss_eqns.D * uu
        α = y[αidx]
        α .*= [1, 1, -1, -1] # flip sign on RF and RR slip angles (modified iso sign convention)

        # get total normal load
        Z = Z0 - y[Zidx]
 
        # compute tire force, ignore camber effect, restoring moment
        uu[Yidx] = tire(Z, α, [0, 0, 0, 0])[1]
        uu[Yidx] .*= [-1, -1, 1, 1] # flip sign on LF and LR tire forces (mirror)

        uu
    end

    println("Solving time history for steer sweep...")
    ptr1(x, t) = u_vec1(x, t, :sweep)
    yoft_yaw_sweep = ltisim(result, ptr1, (t1, 2*t2))

    # get lateral force inputs as a matrix
    Y = hcat(yoft_yaw_sweep.u...)[Yidx, :]
    # sum columns to get total lateral force and divide by total weight to get lateral acceleration in g
    acc = sum(Y, dims=1)[1, :] / sum(Z0)
    # display(ltiplot(yoft_yaw_sweep, [acc yoft_yaw_sweep.t/4]; ylabel="Lateral accel'n [g], δ [°]", label=["Lat acc" "Steer angle δ"], yidx=[0], uidx=[0]))

    interp = CubicSpline(yoft_yaw_sweep.t/4, acc)
    gain = interp(0.3)
    println("Steer gain for 0.3 m/s^2 lateral acceleration: ", round(gain, digits=3))

    mult = 4.0
    ptr2(x, t) = u_vec1(x, t, :dlc, mult * gain)

    println("Solving time history for double lane change...")
    pass = true
    while (pass && mult < 8.1)
        println("Testing gain: ", mult)
        yoft_yaw_test = ltisim(result, ptr2, (t1, t2))

        # δ = mult * gain * steer.(yoft_yaw_test.t)
        #display(ltiplot(yoft_yaw_test, δ * dtr; ylabel=", δ [rad]", label=["Steer angle δ"], sidx=["r"], uidx=[0]))
        interp = CubicSpline(yoft_yaw_test[system.sidx["y"], :], yoft_yaw_test.t)
        temp = interp(3.07)
        println("Checking displacement at t = 3.07 s: ", round(temp, digits=3), " m")
        cond1 = temp > 1.84

        max_yaw = minimum(yoft_yaw_test[system.sidx["r"], :])
        println("Maximum yaw rate during DLC: ", round(max_yaw, digits=3), " deg/s")

        interp = CubicSpline(yoft_yaw_test[system.sidx["r"], :], yoft_yaw_test.t)
        temp = interp(4.929)
        println("Checking yaw rate at t = 4.929 s: ", round(temp, digits=3), " deg/s")
        cond2 = temp > max_yaw * 0.35

        temp = interp(5.679)
        println("Checking yaw rate at t = 5.679 s: ", round(temp, digits=3), " deg/s")
        cond3 = temp > max_yaw * 0.20

        println("Conditions: ", cond1, ", ", cond2, ", ", cond3)

        if cond1 && cond2 && cond3
            mult += 0.25
        else
            pass = false
            mult -= 0.25
            println("Final steer gain factor: ", mult)
        end
    end

    yoft_yaw = ltisim(result, ptr2, (t1, t2))
    draw_road!(system, zero, zero, u*(t2-t1))
    animate_history(system, yoft_yaw)


    #####

    u = 50 / 3.6 # 50 km/h in m/s
    cfy = 100000
    cry = 100000
    params = list(; u, m, a, b, tf, tr, hG, Ix, Iy, Iz, kf, kr, cf, cr, krf, krr, muf, mur, cfy, cry, kt, Iw)

    # build system description with no cornering stiffnesses because will use a nonlinear tire model
    system = input_full_car_a_arm_diff(; params, front, rear) # make sure to include all parameters you want to change here
    sensors_animate!(system)
    output = run_eom!(system)
    result = analyze(output; bode=:skip, impulse=:skip, ss=:skip)

    function u_vec2(_, t)
        uu = zeros(length(system.actuators))

        uu[uuidx] = [zofxl(u * t),
            zofxl(u * t - a - b),
            zofxr(u * t),
            zofxr(u * t - a - b)]
        uu
    end

    println("Solving time history for ride quality...")
    yoft_bounce = ltisim(result, u_vec2, (0, 99/u))

    a_z = yoft_bounce[system.sidx["a_z_P"], :]

    rms_pass_acc = sqrt((sum(a_z .^ 2) / length(a_z)))
    println("Unfiltered passenger RMS vertical acceleration: ", round(rms_pass_acc, digits=5), " m/s^2")

    # because our input vector must be a function, we interpolate the output of the previous simulation to get the vertical acceleration at the passenger location, not actually an interpolation, but makes the acceleration a function of time
    interp_z = CubicSpline(a_z, yoft_bounce.t)
    # use a dummy function to ignore the first argument and return the result as a vector
    dummy(_, t) = [interp_z(t)]
    filter = ride_filter()
    println("Applying ride filter to passenger vertical acceleration...")
    yoft_filt = ltisim(filter, dummy, (0, 99/u))

    # compute RMS vertical acceleration at passenger location
    rms_pass_acc = sqrt((sum(yoft_filt[1, :] .^ 2) / length(yoft_filt.t)))
    println("Filtered passenger RMS vertical acceleration: ", round(rms_pass_acc, digits=5), " m/s^2")

    draw_road!(system, zofxl, zofxr, 100)
    animate_history(system, yoft_bounce)

    #####

    η = 0.95 # driveline efficiency
    μ = 0.9 # friction limit
    # assume 5% tire slip, for purpose of computing shift speeds
    slip = 1.05

    ti = [30, 50, 75, 115, 150, 160, 150, 120]
    ωi = [0, 1000, 2000, 3000, 4000, 5000, 6000, 7000]
    te = CubicSpline(ti, ωi)

    # calculate shift speeds (at redline)
    redline = ωi[end]
    vmax = 3.6 * redline * rpm * r / slip / fd ./ gear
    println("Shift speeds [km/h]:")
    display(round.(vmax, digits=2))

    ρ = 1.23
    af = 2.85
    cd = 0.35

    params.u = 0.01
    system = input_full_car_a_arm_diff(; params, front, rear) # make sure to include all parameters you want to change here
    sensors_animate!(system)
    output = run_eom!(system)
    result = analyze(output; bode=:skip, impulse=:skip, ss=:skip)

    xGidx = system.sidx["x"]
    uGidx = system.sidx["u"]
    ωaidx = system.sidx["Rear axle speed"]

    midx = system.aidx["Rear axle torque"]
    Xaidx = system.aidx["Xa"]

    function u_vec3(x, t)

        uu = zeros(length(system.actuators))
        y = result.ss_eqns.C * x

        uoft = y[uGidx]
        uu[Xaidx] = ρ / 2 * af * cd * uoft * abs(uoft)

        n = findnext(y[uGidx] .< vmax, 1) # use speed in km/h to compare against shift speed
        if isnothing(n) # if we are above redline in top gear
            n = length(gear) # use top gear
        end

        ω = y[ωaidx] * gear[n] * fd * slip / rpm
        ω < 0 && (ω = 0)
        ω > redline && (ω = redline)
        mmt = te(ω) * gear[n] * fd * η

        # find maximum traction force limited torque
        Z = Z0 - y[Zidx]
        mmax = μ * (Z[2] + Z[4]) * r #RWD
        if mmt > mmax
            mmt = mmax
        end

        # include rolling resistance loss
        mmt -= (0.013 + 6.5e-6 * uoft^2) * 9.81 * m * sign(uoft) * r

        uu[midx] = mmt

        uu
    end

    println("Solving time history for longitudinal motion...")
    yoft_long = ltisim(result, u_vec3, (t1, 17))
    draw_road!(system, zero, zero, 402.336)
    animate_history(system, yoft_long)

    interp_xt = CubicSpline(yoft_long.t, yoft_long[xGidx, :])
    interp_tu = CubicSpline(yoft_long[uGidx, :], yoft_long.t)

    if yoft_long[xGidx, :][end] > 402.336
        tq = interp_xt(402.336)
        println("Quarter mile time: ", round(tq, digits=2), " s at ", 3.6 * round(interp_tu(tq), digits=2), " km/h.")
    else
        println("Simulation ended before 1/4 mile!  Increase the time interval.")
    end

    ### generate plots of the results

    aidx = ["δ_f"]
    plots = [ltiplot(yoft_yaw; aidx, sidx = i) for i in [["r"],["ϕ", "θ", "β", "α_u"]]]

    sidx = ["z"]
    uidx = [0]
    push!(plots, ltiplot(yoft_yaw; sidx, uidx))

    yidx = [0]
    # lateral forces
    uidx = Yidx
    ylabel = "Lateral forces [N]"
    push!(plots, ltiplot(yoft_yaw; ylabel, yidx, uidx))

    # get tire vertical forces
    Z = Z0' .- yoft_yaw[Zidx, :]'

    uidx = [0]
    label = ["Tire vertical force Z_lf" "Tire vertical force Z_lr" "Tire vertical force Z_rf" "Tire vertical force Z_rr"]
    ylabel = "Vertical forces [N]"
    push!(plots, ltiplot(yoft_yaw, Z; ylabel, label, yidx, uidx))


    # find weight transfer
    ΔZ = 0.5 * [Z[:, 3] - Z[:, 1] Z[:, 4] - Z[:, 2]]

    label = ["Front weight transfer" "Rear weight transfer"]
    ylabel = "Lateral weight transfer [N]"
    push!(plots, ltiplot(yoft_yaw, ΔZ; ylabel, label, yidx, uidx))

    uidx = [0]
    push!(plots, ltiplot(yoft_yaw; uidx, sidx = ["LF Tire α", "LR Tire α", "RF Tire α", "RR Tire α"]))

    # get tire lateral forces
    YY = hcat(yoft_yaw.u...)[Yidx, :]
    acc = sum(YY, dims=1)[1, :] / sum(Z0)
    label = ["ΣY/m"]
    ylabel = "Lateral accel'n [g]"
    p = ltiplot(yoft_yaw, acc; ylabel, label, yidx, uidx)
    push!(plots, p)

    append!(plots, [ltiplot(yoft_bounce; sidx = i, uidx) for i in [["ϕ", "θ"], ["z"]]])

    p = ltiplot(yoft_bounce, [a_z yoft_filt[1,:]]; ylabel="Vertical accel'n [m/s^2]", label=["Unfiltered" "Filtered"], yidx, uidx)
    push!(plots, p)

    # get tire vertical forces
    Z = Z0' .- yoft_bounce[Zidx, :]'

    label = ["Tire vertical force Z_lf" "Tire vertical force Z_lr" "Tire vertical force Z_rf" "Tire vertical force Z_rr"]
    ylabel = "Vertical forces [N]"
    push!(plots, ltiplot(yoft_bounce, Z; ylabel, label, yidx, uidx, ylim=(0,Inf)))

    append!(plots, [ltiplot(yoft_long; sidx = i, uidx) for i in [["x"], ["u"], ["θ"], ["z"]]])

    # plot axle torque
    yidx = [0]
    aidx = ["Rear axle torque"]
    push!(plots, ltiplot(yoft_long; yidx, aidx))

    # get tire vertical forces
    Z = Z0' .- yoft_long[Zidx, :]'

    label = ["Tire vertical force Z_lf" "Tire vertical force Z_lr" "Tire vertical force Z_rf" "Tire vertical force Z_rr"]
    ylabel = "Vertical forces [N]"
    push!(plots, ltiplot(yoft_long, Z; ylabel, label, yidx, uidx))

    println("Plotted results.")
    summarize(result; plots, format)

    #    println("Writing $team_name's result...")
    #    open(joinpath("output", "output.txt"), "a") do io
    #        println(io, "Multiplier, $mult, Ride RMS vertical acceleration, $rms_pass_acc, Drag strip time, $tq")
    #    end

    # generate animations of the mode shapes
    # animate_modes(system, result, true)

end

println("Starting...")

# define a steer function
steer(t) = sin(2π * 0.7 * (t - 2)) * EoM.pulse(t, 2, 2 + 0.75 / 0.7) - EoM.pulse(t, 2 + 0.75 / 0.7, 2.5 + 0.75 / 0.7) + sin(2π * 0.7 * (t - 2.5)) * EoM.pulse(t, 2.5 + 0.75 / 0.7, 2.5 + 1 / 0.7)

# define random road profile functions
zofxl, zofxr = random_road(class=5, dz=0.2, L=100)
#p1 = plot(0:0.005:(t2 - t1), zofxl.((0:0.005:(t2 - t1))*u); label="Left road profile", xlabel="Distance [m]", ylabel="Road height [m]")
#display(p1)

flist = readdir("specifications_student"; join=true)
time = Dates.format(now(), "HH:MM:SS")
!isdir("output") && (mkpath("output"))
open(joinpath("output", "output.txt"), "w") do io
    println(io, "This is the output recorded at $time.")
end

for file in flist
    println("Including file: ", file)
    include(file)
    println("Running $team_name's simulation...")
    open(joinpath("output", "output.txt"), "a") do io
        print(io, "$team_name, ")
    end
    main()
end

println("Done.")

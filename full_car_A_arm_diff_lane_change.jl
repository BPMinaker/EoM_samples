using EoM, EoM_X3D
using PlotlyLight

using DataInterpolations
using Dates
using DelimitedFiles

#format = :screen
format = :html

include(joinpath("models", "input_ex_full_car_A_arm_diff.jl"))

t1 = 0
t2 = 10

r = 0.315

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
 
        # this is a tricky bit
        # technically we have y = Cx + Du, but we also want u = u(y)
        # y gives us the slip angles and normal loads, which we need to compute the tire forces
        # u also holds the steering that we need to compute the slip angles
        # but slip angles don't depend immediately on tire forces
        # so we can set the steer angle input, measure the slip angles and normal loads
        # then compute the tire forces, then return the tire forces as the rest of the input vector

        uu[δidx] = str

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
    yoft_yaw_sweep = ltisim(result, ptr1, (t1, t2))

    # get lateral force inputs as a matrix
    Y = hcat(yoft_yaw_sweep.u...)[Yidx, :]
    # sum columns to get total lateral force and divide by total weight to get lateral acceleration in g
    acc = sum(Y, dims=1)[1, :] / sum(Z0)
    # display(ltiplot(yoft_yaw_sweep, [acc yoft_yaw_sweep.t/4]; ylabel="Lateral accel'n [g], δ [°]", label=["Lat acc" "Steer angle δ"], yidx=[0], uidx=[0]))

    interp = CubicSpline(yoft_yaw_sweep.t/4, acc)
    gain = interp(0.3)
    println("Steer gain for 0.3 m/s^2 lateral acceleration: ", round(gain, digits=3))

    mult = 1.0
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

        if cond2 && cond3
            mult += 0.25
            if !cond1
                println("Not enough lateral displacement to pass, continuing to increase steer gain...")
            end
        else
            pass = false
            mult -= 0.25
            println("Final steer gain factor: ", mult)
        end
    end

    yoft_yaw = ltisim(result, ptr2, (t1, t2))
    # note that the animations here are a bit broken because the large motions assumption is broken around 3D rotations 
    draw_road!(system, zero, zero, u*(t2-t1))
    animate_history(system, yoft_yaw)

    ### generate plots of the results

    aidx = ["δ_f"]
    plots = [ltiplot(yoft_yaw; aidx, sidx = i) for i in [["r"],["y"],["ϕ", "θ", "β", "α_u", "ψ"]]]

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

    println("Plotted results.")
    summarize(result; plots, format)

end

println("Starting...")

# define a steer function
steer(t) = sin(2π * 0.7 * (t - 2)) * EoM.pulse(t, 2, 2 + 0.75 / 0.7) - EoM.pulse(t, 2 + 0.75 / 0.7, 2.5 + 0.75 / 0.7) + sin(2π * 0.7 * (t - 2.5)) * EoM.pulse(t, 2.5 + 0.75 / 0.7, 2.5 + 1 / 0.7)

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


using EoM, EoM_X3D
using DataInterpolations
using Dates
using Plots
plotlyjs()

using DelimitedFiles

#format = :screen
format = :html

include(joinpath("models", "input_ex_full_car_A_arm_diff.jl"))

t1 = 0
t2 = 20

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
    cfy = 1437 * 180 / π # front axle cornering stiffness in N/rad
    cry = 1507 * 180 / π # rear axle cornering stiffness in N/rad
    u = 0.01

    params = list(; u, m, a, b, tf, tr, hG, Ix, Iy, Iz, kf, kr, cf, cr, krf, krr, muf, mur, cfy, cry, kt, Iw)

    η = 0.95 # driveline efficiency
    μ = 0.9 # friction limit
    # assume 5% tire slip, for purpose of computing shift speeds
    slip = 1.05

    # engine data
    ti = [30, 50, 75, 115, 150, 160, 150, 120]
    ωi = [0, 1000, 2000, 3000, 4000, 5000, 6000, 7000]
    te = CubicSpline(ti, ωi)

    # calculate shift speeds (at redline)
    redline = ωi[end]
    vmax = 3.6 * redline * rpm * r / slip / fd ./ gear
    println("Shift speeds [km/h]:")
    display(round.(vmax, digits=2))

    # aero data
    ρ = 1.23
    af = 2.85
    cd = 0.35

    system = input_full_car_a_arm_diff(; params, front, rear) # make sure to include all parameters you want to change here
    sensors_animate!(system)
    output = run_eom!(system)
    result = analyze(output; bode=:skip, impulse=:skip, ss=:skip)

    # get static tire normal loads (kN)
    Z0 = [system.flex_points_name[i].preload[1] for i in ["LF Tire Z", "LR Tire Z", "RF Tire Z", "RR Tire Z"]]

    # find the output indices for tire normal loads
    Zidx = [system.sidx[i] for i in ["LF Tire Z", "LR Tire Z", "RF Tire Z", "RR Tire Z"]]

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
    yoft_long = ltisim(result, u_vec3, (t1, t2))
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

    uidx = [0]
    plots = [ltiplot(yoft_long; sidx = i, uidx) for i in [["x"], ["u"], ["θ"], ["z"]]]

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

end

println("Starting...")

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

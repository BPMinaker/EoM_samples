using EoM, EoM_X3D
using PlotlyLight

using DataInterpolations
using Dates
using DelimitedFiles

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

    u = 50 / 3.6 # 50 km/h in m/s
    cfy = 100000
    cry = 100000

    params = list(; u, m, a, b, tf, tr, hG, Ix, Iy, Iz, kf, kr, cf, cr, krf, krr, muf, mur, cfy, cry, kt, Iw)

    # build system description with no cornering stiffnesses because will use a nonlinear tire model
    system = input_full_car_a_arm_diff(; params, front, rear) # make sure to include all parameters you want to change here
    sensors_animate!(system)
    output = run_eom!(system)
    result = analyze(output; bode=:skip, impulse=:skip, ss=:skip)

   # get static tire normal loads (kN)
    Z0 = [system.flex_points_name[i].preload[1] for i in ["LF Tire Z", "LR Tire Z", "RF Tire Z", "RR Tire Z"]]

    # find the output indices for tire normal loads
    Zidx = [system.sidx[i] for i in ["LF Tire Z", "LR Tire Z", "RF Tire Z", "RR Tire Z"]]

    # find the input indices for bumps
    uuidx = [system.aidx[i] for i in ["LF Tire z", "LR Tire z", "RF Tire z", "RR Tire z"]]

    function u_vec(_, t)
        uu = zeros(length(system.actuators))

        uu[uuidx] = [zofxl(u * t),
            zofxl(u * t - a - b),
            zofxr(u * t),
            zofxr(u * t - a - b)]
        uu
    end

    println("Solving time history for ride quality...")
    yoft_bounce = ltisim(result, u_vec, (0, 99/u))

    a_z = yoft_bounce[system.sidx["a_z_P"], :]

    rms_pass_acc = sqrt((sum(a_z .^ 2) / length(a_z)))
    println("Unfiltered passenger RMS vertical acceleration: ", round(rms_pass_acc, digits=5), " m/s^2")

    # because our input vector must be a function, we interpolate the output of the previous simulation to get the vertical acceleration at the passenger location, not actually an interpolation, but makes the acceleration a function of time
    interp_z = CubicSpline(a_z, yoft_bounce.t)
    # use a dummy function to ignore the first argument and return the result as a vector
    dummy(_, t) = [interp_z(t)]
    # get the preprogrammed governing equations of the filter
    filter = ride_filter()
    println("Applying ride filter to passenger vertical acceleration...")
    yoft_filt = ltisim(filter, dummy, (0, 99/u))

    # compute RMS vertical acceleration at passenger location
    rms_pass_acc = sqrt((sum(yoft_filt[1, :] .^ 2) / length(yoft_filt.t)))
    println("Filtered passenger RMS vertical acceleration: ", round(rms_pass_acc, digits=5), " m/s^2")

    draw_road!(system, zofxl, zofxr, 100)
    animate_history(system, yoft_bounce)

    ### generate plots of the results

    uidx = [0]
    plots = [ltiplot(yoft_bounce; sidx = i, uidx) for i in [["ϕ", "θ"], ["z"],["a_z_P"]]]

    yidx=[0]
    p = ltiplot(yoft_bounce, [a_z yoft_filt[1,:]]; ylabel="Vertical accel'n [m/s^2]", label=["Unfiltered" "Filtered"], yidx, uidx)
    push!(plots, p)

    # get tire vertical forces
    Z = Z0' .- yoft_bounce[Zidx, :]'

    label = ["Tire vertical force Z_lf" "Tire vertical force Z_lr" "Tire vertical force Z_rf" "Tire vertical force Z_rr"]
    ylabel = "Vertical forces [N]"
    push!(plots, ltiplot(yoft_bounce, Z; ylabel, label, yidx, uidx, ylim=(0,Inf)))

    println("Plotted results.")
    summarize(result; plots, format)

end

println("Starting...")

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

using EoM, EoM_X3D
using PlotlyLight

format = :screen
# format = :html

include(joinpath("models", "input_ex_yaw_plane.jl"))
include(joinpath("models", "driver.jl"))
include(joinpath("models", "track.jl"))

function main()

    # here you can enter your vehicle specs by name, including m, Iz, a, b, cf, cr; make sure you add the property you want to set to the argument list of `input_ex_yaw_plane()` below after you set it; properties you don't set will use defaults defined in `input_ex_yaw_plane()`

    dpr = 180 / π

    u = 20

    m = 1914 # mass
    a = 1.473 # front wheelbase
    b = 1.503 # rear wheelbase
    Iz = 2600 # inertia
    cf = 2 * 1437 * dpr # front axle cornering stiffness in N/rad
    cr = 2 * 1507 * dpr # rear axle cornering stiffness in N/rad

    df = 2 * 34 * dpr # front axle self-aligning moment stiffness in Nm/rad
    dr = 2 * 38 * dpr # rear axle self-aligning moment stiffness in Nm/rad

    ptf = df / cf # front pneumatic trail
    ptr = dr / cr # rear pneumatic trail

    system = input_ex_yaw_plane(; u, m, a, b, Iz, cf, cr, ptf, ptr)
    sensors_animate!(system)
    output = run_eom!(system)
    result = analyze(output; impulse = :skip, bode = :skip)

    # define input function to be steer
    function u_vec(x, t)

        y = result.ss_eqns.C * x
        # get vehicle location and heading from sensors (y is the output vector)
        offset = y[system.sidx["y"]]
        heading = y[system.sidx["ψ"]] / dpr 
        [-dpr * driver(a+b, offset, heading, u * t)]
    end

    # define time interval
    t1 = 0
    t2 = 15
    yoft = ltisim(result, u_vec, (t1, t2))
    # notation conflict, y is system output vector, but also lateral displacement
    # so call the output vector yoft, for y of t, to avoid confusion
    draw_road!(system, zero, zero, u*(t2-t1))
    animate_history(system, yoft)

    # generate plots of the time history
    plots = [ltiplot(yoft; sidx = i) for i in [["r"], ["β"], ["α_f", "α_r", "α_u"], ["a_y"]]]

    # plot path, noting that it is not even close to uniform scaling, x ~ 300 m, y ~ 2.5 m
    # becasue this plot is not a function of time, we need to use the EoM.plot function
    yidx= system.sidx["y"]

    x = u * yoft.t
    # keep location (first element), but remove heading and curvature, so we can plot the path
    track_y(x) = track(x)[1]
    path = track_y.(x)
    p5 = plot()
    p5(x=x, y=yoft[yidx, :], name="Path") 
    p5(x=x, y=path, name="Target path")
    p5.layout.xaxis.title.text = "x [m]"
    p5.layout.yaxis.title.text = "y [m]"
    push!(plots, p5)

    # write all the results; steady state plots of outputs (except y and ψ, which don't reach steady state), eignenvalues, bode plots, time history plots
    summarize(result; plots, format)

end

println("Starting...")
main()
println("Done.")

using EoM, EoM_X3D
using PlotlyLight

include(joinpath("models", "input_ex_2_dof_cross_axis_double_pendulum.jl"))

# format = :screen
format = :html

function main()

    vpts = 0:0.1:10
    vpt_name = ["ω" "Angular speed" "[rad/s]"]

    system = [input_ex_2_dof_cross_axis_double_pendulum(ω=x) for x in vpts] 
    output = run_eom!.(system)
    result = analyze.(output; ss=:skip)

    summarize(vpts, result; vpt_name, format)

    animate_modes(system[end], result[end])

end

println("Starting...")
main()
println("Done.")

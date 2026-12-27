using EoM, EoM_X3D
using PlotlyLight

include(joinpath("models", "input_ex_cross_axis_double_pendulum.jl"))

# format = :screen
format = :html

function main()

    system = input_ex_cross_axis_double_pendulum()
    output = run_eom!(system)
    result = analyze(output)

    summarize(result; format)

    animate_modes(system, result)

end

println("Starting...")
main()
println("Done.")

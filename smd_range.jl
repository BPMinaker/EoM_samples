using EoM
using PlotlyLight

format = :screen
#format = :html

include(joinpath("models", "input_ex_smd.jl"))
# this file repeats the spring mass damper example, but shows how we can analyze a series of systems, using Julia's dot notation

function main()

    # set stiffness and mass so that ω_n is 1 Hz (2π rad/s), note that ζ = 1 (critical damping) is therefore c = 4π (from ζ = c/2√km)
    k = 4π^2
    m = 1.0
    c_cr = 2 * (k * m)^0.5

    # then we define the range of values for c, from 0 to 1.5 times critical
    vpts = range(0, 1.5 * c_cr; length=151)
    vpt_name = ["c" "Damping coefficient" "N/(m/s)"]

    # we generate our vector of systems, one entry for each value of c
    system = [input_ex_smd(; k, m, c=x) for x in vpts]

    # we take the vector of input systems, and generate the equations for all of them, using dot notation
    output = run_eom!.(system)

    # we take the vector of output equations, and analyze all of them, again using dot notation
    # find impulse response for first output only, i.e., displacement, skip the steady state response
    result = analyze.(output; impulse=[1,0,0,0], ss=:skip)

    # now, just for fun, let's plot ms^2 + cs + k over a range of s, to confirm how the roots align with our eigenvalues
    p1 = plot()
    p1.layout.xaxis.title.text = "s [rad/s]"
    p1.layout.yaxis.title.text =  "p(s) [N/m]"

    s = -20:25/200:5
    c = 0
    p(x) = (m * x^2 + c * x + k)

    for i in vpts[1:15:end]
        c = i
        p1(x=s, y=p.(s), name="c = $(my_round(i))")
    end
 
    # now we can overlay the eigenvalues on the plots, and they should land on the zero crossings (real root - overdamped), or the minimum if there is no zero crossing (complex root)
    # get the eigenvalues
    evals = getproperty.(result[1:15:end], :e_val)
    # stack the vector of vectors into one long vector
    val1 = vcat(evals...)
    # loop of every entry and find the index of every entry that has a unique square (to eliminate complex conjugates)
    idx = unique(i -> (val1[i])^2, eachindex(val1))
    # keep those entries
    val1=val1[idx]
    # plot the real part vs the square of the imaginary part
    p1(x=real.(val1), y=imag.(val1).^2, name="e-vals", mode = "markers", marker=(size=8, symbol="circle", line=(color="black", width=1)))

    plots = [p1]

    # the `summarize()` function has been written using another feature of Julia, called `multiple dispatch`, which allows the same function to do different things, depending on the type of arguments, `summarize()` recognizes if `result` is a vector, and if so, it drops the tables, and gives a series of plots instead

    summarize(vpts, result; vpt_name, plots, format)

end

println("Starting...")
main()
println("Done.")

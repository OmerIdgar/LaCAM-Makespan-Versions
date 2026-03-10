# experimental scripts for the MAPF benchmark

import CSV
import Dates
import Base.Threads
import YAML
import Glob: glob
using DataFrames
using Query
import Statistics: mean, median
using InteractiveUtils

# round
r = (x) -> round(x, digits = 3)

function print_summary(csv_filename::String)
    df = CSV.File(csv_filename) |> DataFrame
    num_total = df |> @count()
    num_solved = df |> @filter(_.solved == 1) |> @count()
    num_solved_optimally = df |> @filter(_.solved_status == "solved optimally") |> @count()
    if num_solved == 0
        println("solved: $(num_solved)/$(num_total)=$(num_solved/num_total)")
        return
    end
    comp_time = df |> @filter(_.solved == 1) |> @map(_.comp_time) |> collect
    describe = (x) -> "max=$(r(maximum(x)))\tmean=$(r(mean(x)))\tmed=$(r(median(x)))"
    println(
        "solved: $(num_solved)/$(num_total)=$(r(num_solved/num_total))" *
        "\tsolved optimally: $(num_solved_optimally)/$(num_total)=$(r(num_solved_optimally/num_total))" *
        "\tcomp_time(ms): $(describe(comp_time))",
    )
end

function main(config_files...)
    # load experimental setting
    config = merge(map(YAML.load_file, config_files)...)
    exec_file = get(config, "exec_file", joinpath(@__DIR__, "..", "build", "main"))
    println("Loaded config from: ", config_files)
    println("Executor file: ", exec_file)
    seed_start = get(config, "seed_start", 1)
    seed_end = get(config, "seed_end", seed_start)
    time_limit_sec = get(config, "time_limit_sec", 10)
    time_limit_sec_force = get(config, "time_limit_sec_force", time_limit_sec + 30)
    scen_group = get(config, "scen", "scen-random")
    num_min_agents = get(config, "num_min_agents", 10)
    num_max_agents = get(config, "num_max_agents", 1000)
    scen_num_start = get(config, "scen_num_start", 1)
    scen_num_end = get(config, "scen_num_end", 25)
    num_interval_agents = get(config, "num_interval_agents", 10)
    solver_name = get(config, "solver_name", "unnamed")
    solver_options = get(config, "solver_options", [])
    maps = get(config, "maps", Vector{String}())
    objectives = get(config, "objectives", Vector{String}())
    if isempty(objectives)
        objectives = ["sum-of-costs"]
    end

    objective_map = Dict("makespan" => "1", "sum-of-costs" => "2")
    objective_map_back = Dict("1" => "makespan", "2" => "sum-of-costs")
    objectives = [haskey(objective_map, obj) ? objective_map[obj] : obj for obj in objectives]
    

    date_str = replace(string(Dates.now()), ":" => "-")
    root_dir = joinpath(get(config, "root", joinpath(pwd(), "..", "data", "exp")), date_str)
    !isdir(root_dir) && mkpath(root_dir)

    # save configuration file
    io = IOBuffer()
    versioninfo(io, verbose = true)
    additional_info = Dict(
        "date" => date_str,
        "nthreads" => Threads.nthreads(),
        "env" => String(take!(io)),
    )
    YAML.write_file(joinpath(root_dir, "config.yaml"), merge(config, additional_info))

    # generate iterators
    loops =
        readdir(joinpath(@__DIR__, "scen", scen_group)) |>
        @filter(x -> begin
            m = match(r"(\d+)\.scen$", x)
            if isnothing(m)
                false
            else
                num = parse(Int, m.captures[1])
                return (num >= scen_num_start) && (num <= scen_num_end)
            end
        end) |>
        @map(x -> joinpath(@__DIR__, "scen", scen_group, x)) |>
        @filter(
            x -> last(split(match(r"\d+\t(.+).map\t.+", readlines(x)[2])[1], "/")) in maps
        ) |>
        @map(
            x -> begin
                lines = readlines(x)
                N_max = min(length(lines) - 1, num_max_agents)
                map_name = joinpath(
                    @__DIR__,
                    "map",
                    last(split(match(r"\d+\t(.+).map\t(.+)", lines[2])[1], "/")) * ".map",
                )
                agents = collect(num_min_agents:num_interval_agents:N_max)
                (isempty(agents) || last(agents) != N_max) && push!(agents, N_max)
                vcat(
                    Iterators.product(
                        [x],
                        [map_name],
                        objectives,   # objective (as "1" or "2")
                        agents,
                        collect(seed_start:seed_end),
                    )...,
                )
            end
        ) |>
        collect |>
        x -> vcat(x...) |> x -> enumerate(x) |> collect

    println("Total number of tasks: ", length(loops))
    println("Number of maps: ", length(maps))
    println("Number of scenarios: ", length(loops) / length(maps))
    println("Number of agents: ", num_min_agents, " to ", num_max_agents)
    println("Time limit: ", time_limit_sec, " sec")
    println("Time limit (force): ", time_limit_sec_force, " sec")
    println("Solver name: ", solver_name)
    println("Solver options: ", solver_options)
    println("Root directory: ", root_dir)
    println("Date: ", date_str)
    println("Seed: ", seed_start, " to ", seed_end)
    println("Number of threads: ", Threads.nthreads())
    # prepare tmp directory
    tmp_dir = joinpath(@__DIR__, "tmp", "run-$(Dates.now())")
    !isdir(tmp_dir) && mkpath(tmp_dir)

    # main loop
    num_total_tasks = length(loops)
    cnt_fin = Threads.Atomic{Int}(0)
    cnt_solved = Threads.Atomic{Int}(0)
    cnt_solved_optimally = Threads.Atomic{Int}(0)
    result = Vector{Any}(undef, num_total_tasks)
    t_start = Base.time_ns()

    Threads.@threads for (k, (scen_file, map_file, objective, N, seed)) in loops
        output_file = joinpath(tmp_dir, "result-$(k).txt")
        command = [
            "timeout",
            "$(time_limit_sec_force)s",
            exec_file,
            "-m",
            map_file,
            "-i",
            scen_file,
            "-N",
            N,
            "--objective",
            objective,
            "-o",
            output_file,
            "-t",
            time_limit_sec,
            "-s",
            seed,
            "-l",
            solver_options...,
        ]
        try
            run(pipeline(`$command`))
        catch e
            nothing
        end
        
        fields_to_collect = [
            :checkpoints,
            :comp_time_initial_solution,
            :cost_initial_solution,
            :search_iteration,
            :num_high_level_node,
            :num_low_level_node,
            :num_exp_high_level_node,
            :num_exp_low_level_node,
            :num_pruned_high_level_node,
            :num_generated_and_accepted_high_level_node,
            :hnode_gen_hist,
            :hnode_exp_hist,
            :hnode_pruned_hist,
            :hnode_gen_accepted_hist,
            :lnode_gen_hist,
            :lnode_exp_hist,
            :hnode_exp_pruned_hist,
            :hnode_gen_f_lt,
            :hnode_gen_f_eq,
            :hnode_gen_f_gt,
            :hnode_exp_f_lt,
            :hnode_exp_f_eq,
            :hnode_exp_f_gt,
            :hnode_pruned_f_lt,
            :hnode_pruned_f_eq,
            :hnode_pruned_f_gt,
            :hnode_gen_accepted_f_lt,
            :hnode_gen_accepted_f_eq,
            :hnode_gen_accepted_f_gt,
            :lnode_gen_f_lt,
            :lnode_gen_f_eq,
            :lnode_gen_f_gt,
            :lnode_exp_f_lt,
            :lnode_exp_f_eq,
            :lnode_exp_f_gt,
            :hnode_exp_pruned_f_lt,
            :hnode_exp_pruned_f_eq,
            :hnode_exp_pruned_f_gt,
            :solved_status,
            :bound,
            :num_node_gen,
        ]

        # store results
        row = Dict(
            :solver => solver_name,
            :num_agents => N,
            :map_name => last(split(map_file, "/")),
            :scen_group => scen_group,
            :scen => last(split(scen_file, "/")),
            :seed => seed,
            :time_limit_sec => time_limit_sec,
            :time_limit_sec_force => time_limit_sec_force,
            :solved => 0,
            :solved_status => "",
            :objective => "",
            :num_node_gen => 0,
            :comp_time => 0,
            :soc => 0,
            :soc_lb => 0,
            :makespan => 0,
            :makespan_lb => 0,
            :sum_of_loss => 0,
            :sum_of_loss_lb => 0,
            :checkpoints => "",
            :comp_time_initial_solution => 0,
            :cost_initial_solution => 0,
            :search_iteration => 0,
            :num_high_level_node => 0,
            :num_low_level_node => 0,
            :num_exp_high_level_node => 0,
            :num_exp_low_level_node => 0,
            :num_pruned_high_level_node => 0,
            :num_generated_and_accepted_high_level_node => 0,
            :hnode_gen_hist => "",
            :hnode_exp_hist => "",
            :hnode_pruned_hist => "",
            :hnode_gen_accepted_hist => "",
            :lnode_gen_hist => "",
            :lnode_exp_hist => "",
            :hnode_exp_pruned_hist => "",
            :hnode_gen_f_lt => 0,
            :hnode_gen_f_eq => 0,
            :hnode_gen_f_gt => 0,
            :hnode_exp_f_lt => 0,
            :hnode_exp_f_eq => 0,
            :hnode_exp_f_gt => 0,
            :hnode_pruned_f_lt => 0,
            :hnode_pruned_f_eq => 0,
            :hnode_pruned_f_gt => 0,
            :hnode_gen_accepted_f_lt => 0,
            :hnode_gen_accepted_f_eq => 0,
            :hnode_gen_accepted_f_gt => 0,
            :lnode_gen_f_lt => 0,
            :lnode_gen_f_eq => 0,
            :lnode_gen_f_gt => 0,
            :lnode_exp_f_lt => 0,
            :lnode_exp_f_eq => 0,
            :lnode_exp_f_gt => 0,
            :hnode_exp_pruned_f_lt => 0,
            :hnode_exp_pruned_f_eq => 0,
            :hnode_exp_pruned_f_gt => 0,
            :bound => 0,
            :id_iterations => 0,
            :command => join(command, " "),
        )

        for f in fields_to_collect
            colname = Symbol(string(f) * "_all")
            if occursin("solved_status", string(f)) || occursin("checkpoints", string(f)) || occursin("hist", string(f))
                row[colname] = String[]
            else
                row[colname] = Int[]
            end
        end


        if isfile(output_file)
            for line in readlines(output_file)
                m = match(r"soc=(\d+)", line)
                !isnothing(m) && (row[:soc] = parse(Int, m[1]))
                m = match(r"soc_lb=(\d+)", line)
                !isnothing(m) && (row[:soc_lb] = parse(Int, m[1]))
                m = match(r"makespan=(\d+)", line)
                !isnothing(m) && (row[:makespan] = parse(Int, m[1]))
                m = match(r"makespan_lb=(\d+)", line)
                !isnothing(m) && (row[:makespan_lb] = parse(Int, m[1]))
                m = match(r"sum_of_loss=(\d+)", line)
                !isnothing(m) && (row[:sum_of_loss] = parse(Int, m[1]))
                m = match(r"sum_of_loss_lb=(\d+)", line)
                !isnothing(m) && (row[:sum_of_loss_lb] = parse(Int, m[1]))
                m = match(r"comp_time=(\d+)", line)
                !isnothing(m) && (row[:comp_time] = parse(Int, m[1]))
                m = match(r"solved=(\d+)", line)
                if !isnothing(m)
                    row[:solved] = parse(Int, m[1])
                    (row[:solved] == 1) && (Threads.atomic_add!(cnt_solved, 1))
                end
                m = match(r"^solved_status=(.*)", line)
                if !isnothing(m)
                    row[:solved_status] = m[1]
                    push!(row[:solved_status_all], m[1])
                    (row[:solved_status] == "solved optimally") && (Threads.atomic_add!(cnt_solved_optimally, 1))
                end
                m = match(r"objective=(\d+)", line)
                !isnothing(m) && (row[:objective] = objective_map_back[m[1]])
                m = match(r"checkpoints=(.+)", line)
                !isnothing(m) && (row[:checkpoints] = m[1])
                !isnothing(m) && (push!(row[:checkpoints_all], m[1]))
                m = match(r"comp_time_initial_solution=(\d+)", line)
                !isnothing(m) && (row[:comp_time_initial_solution] = parse(Int, m[1]))
                !isnothing(m) && (push!(row[:comp_time_initial_solution_all], parse(Int, m[1])))
                m = match(r"cost_initial_solution=(\d+)", line)
                !isnothing(m) && (row[:cost_initial_solution] = parse(Int, m[1]))
                !isnothing(m) && (push!(row[:cost_initial_solution_all], parse(Int, m[1])))
                m = match(r"search_iteration=(\d+)", line)
                !isnothing(m) && (row[:search_iteration] = parse(Int, m[1]))
                !isnothing(m) && (push!(row[:search_iteration_all], parse(Int, m[1])))
                m = match(r"num_high_level_node=(\d+)", line)
                !isnothing(m) && (row[:num_high_level_node] = parse(Int, m[1]))
                !isnothing(m) && (push!(row[:num_high_level_node_all], parse(Int, m[1])))
                m = match(r"num_low_level_node=(\d+)", line)
                !isnothing(m) && (row[:num_low_level_node] = parse(Int, m[1]))
                !isnothing(m) && (push!(row[:num_low_level_node_all], parse(Int, m[1])))
                m = match(r"num_exp_high_level_node=(\d+)", line)
                !isnothing(m) && (row[:num_exp_high_level_node] = parse(Int, m[1]))
                !isnothing(m) && (push!(row[:num_exp_high_level_node_all], parse(Int, m[1])))
                m = match(r"num_exp_low_level_node=(\d+)", line)
                !isnothing(m) && (row[:num_exp_low_level_node] = parse(Int, m[1]))
                !isnothing(m) && (push!(row[:num_exp_low_level_node_all], parse(Int, m[1])))
                m = match(r"num_pruned_high_level_node=(\d+)", line)
                !isnothing(m) && (row[:num_pruned_high_level_node] = parse(Int, m[1]))
                !isnothing(m) && (push!(row[:num_pruned_high_level_node_all], parse(Int, m[1])))
                m = match(r"num_generated_and_accepted_high_level_node=(\d+)", line)
                !isnothing(m) && (row[:num_generated_and_accepted_high_level_node] = parse(Int, m[1]))
                !isnothing(m) && (push!(row[:num_generated_and_accepted_high_level_node_all], parse(Int, m[1])))
                m = match(r"id_iterations=(\d+)", line)
                !isnothing(m) && (row[:id_iterations] = parse(Int, m[1]))
                m = match(r"bound=(\d+)", line)
                !isnothing(m) && (row[:bound] = parse(Int, m[1]))
                !isnothing(m) && (push!(row[:bound_all], parse(Int, m[1])))
                m = match(r"num_node_gen=(\d+)", line)
                !isnothing(m) && (row[:num_node_gen] = parse(Int, m[1]))
                !isnothing(m) && (push!(row[:num_node_gen_all], parse(Int, m[1])))
                # New histogram fields
                m = match(r"^hnode_gen_hist=\{(.+)\}", line)
                if !isnothing(m)
                    row[:hnode_gen_hist] = "{" * m[1] * "}"
                    push!(row[:hnode_gen_hist_all], "{" * m[1] * "}")
                end
                m = match(r"^hnode_exp_hist=\{(.+)\}", line)
                if !isnothing(m)
                    row[:hnode_exp_hist] = "{" * m[1] * "}"
                    push!(row[:hnode_exp_hist_all], "{" * m[1] * "}")
                end
                m = match(r"^hnode_pruned_hist=\{(.+)\}", line)
                if !isnothing(m)
                    row[:hnode_pruned_hist] = "{" * m[1] * "}"
                    push!(row[:hnode_pruned_hist_all], "{" * m[1] * "}")
                end
                m = match(r"^hnode_gen_accepted_hist=\{(.+)\}", line)
                if !isnothing(m)
                    row[:hnode_gen_accepted_hist] = "{" * m[1] * "}"
                    push!(row[:hnode_gen_accepted_hist_all], "{" * m[1] * "}")
                end
                m = match(r"^lnode_gen_hist=\{(.+)\}", line)
                if !isnothing(m)
                    row[:lnode_gen_hist] = "{" * m[1] * "}"
                    push!(row[:lnode_gen_hist_all], "{" * m[1] * "}")
                end
                m = match(r"^lnode_exp_hist=\{(.+)\}", line)
                if !isnothing(m)
                    row[:lnode_exp_hist] = "{" * m[1] * "}"
                    push!(row[:lnode_exp_hist_all], "{" * m[1] * "}")
                end
                m = match(r"^hnode_exp_pruned_hist=\{(.+)\}", line)
                if !isnothing(m)
                    row[:hnode_exp_pruned_hist] = "{" * m[1] * "}"
                    push!(row[:hnode_exp_pruned_hist_all], "{" * m[1] * "}")
                end
                
                # F-value analysis fields  
                m = match(r"^hnode_gen_f<\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_gen_f_lt] = parse(Int, m[1])
                    push!(row[:hnode_gen_f_lt_all], parse(Int, m[1]))
                end
                m = match(r"^hnode_gen_f=\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_gen_f_eq] = parse(Int, m[1])
                    push!(row[:hnode_gen_f_eq_all], parse(Int, m[1]))
                end
                m = match(r"^hnode_gen_f>\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_gen_f_gt] = parse(Int, m[1])
                    push!(row[:hnode_gen_f_gt_all], parse(Int, m[1]))
                end
                
                m = match(r"^hnode_exp_f<\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_exp_f_lt] = parse(Int, m[1])
                    push!(row[:hnode_exp_f_lt_all], parse(Int, m[1]))
                end
                m = match(r"^hnode_exp_f=\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_exp_f_eq] = parse(Int, m[1])
                    push!(row[:hnode_exp_f_eq_all], parse(Int, m[1]))
                end
                m = match(r"^hnode_exp_f>\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_exp_f_gt] = parse(Int, m[1])
                    push!(row[:hnode_exp_f_gt_all], parse(Int, m[1]))
                end
                
                m = match(r"^hnode_pruned_f<\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_pruned_f_lt] = parse(Int, m[1])
                    push!(row[:hnode_pruned_f_lt_all], parse(Int, m[1]))
                end
                m = match(r"^hnode_pruned_f=\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_pruned_f_eq] = parse(Int, m[1])
                    push!(row[:hnode_pruned_f_eq_all], parse(Int, m[1]))
                end
                m = match(r"^hnode_pruned_f>\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_pruned_f_gt] = parse(Int, m[1])
                    push!(row[:hnode_pruned_f_gt_all], parse(Int, m[1]))
                end
                
                m = match(r"^hnode_gen_accepted_f<\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_gen_accepted_f_lt] = parse(Int, m[1])
                    push!(row[:hnode_gen_accepted_f_lt_all], parse(Int, m[1]))
                end
                m = match(r"^hnode_gen_accepted_f=\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_gen_accepted_f_eq] = parse(Int, m[1])
                    push!(row[:hnode_gen_accepted_f_eq_all], parse(Int, m[1]))
                end
                m = match(r"^hnode_gen_accepted_f>\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_gen_accepted_f_gt] = parse(Int, m[1])
                    push!(row[:hnode_gen_accepted_f_gt_all], parse(Int, m[1]))
                end
                
                m = match(r"^lnode_gen_f<\d+=(\d+)", line)
                if !isnothing(m)
                    row[:lnode_gen_f_lt] = parse(Int, m[1])
                    push!(row[:lnode_gen_f_lt_all], parse(Int, m[1]))
                end
                m = match(r"^lnode_gen_f=\d+=(\d+)", line)
                if !isnothing(m)
                    row[:lnode_gen_f_eq] = parse(Int, m[1])
                    push!(row[:lnode_gen_f_eq_all], parse(Int, m[1]))
                end
                m = match(r"^lnode_gen_f>\d+=(\d+)", line)
                if !isnothing(m)
                    row[:lnode_gen_f_gt] = parse(Int, m[1])
                    push!(row[:lnode_gen_f_gt_all], parse(Int, m[1]))
                end
                
                m = match(r"^lnode_exp_f<\d+=(\d+)", line)
                if !isnothing(m)
                    row[:lnode_exp_f_lt] = parse(Int, m[1])
                    push!(row[:lnode_exp_f_lt_all], parse(Int, m[1]))
                end
                m = match(r"^lnode_exp_f=\d+=(\d+)", line)
                if !isnothing(m)
                    row[:lnode_exp_f_eq] = parse(Int, m[1])
                    push!(row[:lnode_exp_f_eq_all], parse(Int, m[1]))
                end
                m = match(r"^lnode_exp_f>\d+=(\d+)", line)
                if !isnothing(m)
                    row[:lnode_exp_f_gt] = parse(Int, m[1])
                    push!(row[:lnode_exp_f_gt_all], parse(Int, m[1]))
                end
                
                m = match(r"^hnode_exp_pruned_f<\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_exp_pruned_f_lt] = parse(Int, m[1])
                    push!(row[:hnode_exp_pruned_f_lt_all], parse(Int, m[1]))
                end
                m = match(r"^hnode_exp_pruned_f=\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_exp_pruned_f_eq] = parse(Int, m[1])
                    push!(row[:hnode_exp_pruned_f_eq_all], parse(Int, m[1]))
                end
                m = match(r"^hnode_exp_pruned_f>\d+=(\d+)", line)
                if !isnothing(m)
                    row[:hnode_exp_pruned_f_gt] = parse(Int, m[1])
                    push!(row[:hnode_exp_pruned_f_gt_all], parse(Int, m[1]))
                end
            end
            rm(output_file)
        end
        result[k] = NamedTuple{Tuple(keys(row))}(values(row))
        Threads.atomic_add!(cnt_fin, 1)
        print(
            "\r" *
            "$(r((Base.time_ns() - t_start) / 1.0e9)) sec" *
            "\t$(cnt_fin[])/$(num_total_tasks) " *
            "($(r(cnt_fin[]/num_total_tasks*100))%)" *
            " tasks have been finished, " *
            " solved: $(cnt_solved[])/$(cnt_fin[]) ($(r(cnt_solved[]/cnt_fin[]*100))%), "  *
            " solved optimally: $(cnt_solved_optimally[])/$(cnt_fin[]) ($(r(cnt_solved_optimally[]/cnt_fin[]*100))%)",
        )
    end

    # save result
    result_file = joinpath(root_dir, "result.csv")
    println("\nSaving results to: ", result_file)
    CSV.write(result_file, result)
    println()
    print_summary(result_file)
    rm(tmp_dir; recursive = true)
end

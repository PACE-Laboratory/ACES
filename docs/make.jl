using Documenter

const REPOSITORY_ROOT = normpath(joinpath(@__DIR__, ".."))
const DOCUMENTATION_SOURCE = joinpath(@__DIR__, "src")

using ACES

const THEORY_PAGES = [
    "Simulation" => "theory/simulation.md",
    "Rigid-Body Dynamics" => "theory/rigid-body.md",
    "Environment" => "theory/environment.md",
    "Wind" => "theory/wind.md",
    "Aerodynamics" => "theory/aerodynamics.md",
    "Actuators" => "theory/actuators.md",
    "Estimation" => "theory/estimation.md",
    "Control" => "theory/control.md",
]

const CODE_PAGES = [
    ("Simulation", "julia/src/CODE.md", "code/simulation.md"),
    ("Rigid-Body Dynamics", "julia/src/models/rigid_body/CODE.md", "code/rigid-body.md"),
    ("Environment", "julia/src/models/environment/CODE.md", "code/environment.md"),
    ("Wind", "julia/src/models/wind/CODE.md", "code/wind.md"),
    ("Aerodynamics", "julia/src/models/aerodynamics/CODE.md", "code/aerodynamics.md"),
    ("Actuators", "julia/src/models/actuators/CODE.md", "code/actuators.md"),
    ("Estimation", "julia/src/models/estimation/CODE.md", "code/estimation.md"),
    ("Control", "julia/src/models/control/CODE.md", "code/control.md"),
]

"""Stage a canonical repository Markdown file for processing by Documenter."""
function stage_page(source_path::AbstractString, destination_path::AbstractString)
    source = joinpath(REPOSITORY_ROOT, source_path)
    destination = joinpath(DOCUMENTATION_SOURCE, destination_path)
    mkpath(dirname(destination))

    edit_url = relpath(source, dirname(destination))
    open(destination, "w") do io
        println(io, "```@meta")
        println(io, "EditURL = ", repr(edit_url))
        println(io, "```")
        println(io)
        write(io, read(source, String))
    end
end

stage_page("NOTATION.md", "notation.md")
foreach(THEORY_PAGES) do (_, path)
    stage_page(path, path)
end
foreach(CODE_PAGES) do (_, source, destination)
    stage_page(source, destination)
end

const THEORY_PAGE_PATHS = last.(THEORY_PAGES)
const CODE_PAGE_PATHS = last.(CODE_PAGES)

makedocs(
    sitename = "ACES",
    authors = "Jeremy W. Hopwood",
    modules = [ACES],
    checkdocs = :public,
    source = "src",
    build = "build",
    pages = [
        "Home" => "index.md",
        "Notation" => "notation.md",
        "Documentation" => [title => destination for (title, _, destination) in CODE_PAGES],
        "Theory" => THEORY_PAGES,
    ],
    # Emit links to concrete HTML files so the site also works when opened
    # directly from docs/build/ without a local web server.
    format = Documenter.HTML(
        prettyurls = false,
        edit_link = "main",
        inventory_version = pkgversion(ACES),
    ),
)

if get(ENV, "CI", "false") == "true"
    deploydocs(
        repo = "github.com/PACE-Laboratory/ACES.git",
        devbranch = "main",
    )
end

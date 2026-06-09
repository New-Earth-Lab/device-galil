using LinearAlgebra
using Gclib

const DType = Float32
const COUNTS_PER_MM::Float64 = 32768.0

# These are our variables for the service plus a state machine context to keep
# track of our current state.
Base.@kwdef mutable struct GalilHsm <: Hsm.AbstractStateMachine
    # This tracks the state of the block
    context::Hsm.StateMachineContext=Hsm.StateMachineContext()
    connection::Union{Nothing, GCon} = nothing

    ###### These are our set-able variables
    address::String="192.168.0.142"
end



# These variables are the externally visible state
# that will be reported to any listeners when requested.
function RTCBlock.statevariables(sm::GalilHsm)
    state =  (;
        address=sm.address,
    )

    return state
end

const sm = GalilHsm()

include("generic-device-state-machine.jl")

function move_axis(conn::GCon, axis::Char, position::Float64)
    @info "Moving axis $(axis): $(position)"
    try
        # Enable axis, set position, and begin motion
        position_mm = round(Int64, position * COUNTS_PER_MM)
        cmd(Nothing, conn, "SH$(axis); PA$(axis)=$(position_mm); BG$(axis);")

        # Wait for motion to complete, then disable
        motion_complete(conn, string(axis))
        cmd(Nothing, conn, "MO$(axis);")
    catch
        throw(Gclib.GCLibError(cmd(conn, "TC1")))
    end
end

function home_axis(conn::GCon, axis::Char)
    @info "Homing axis $(axis)"
    try
        # Turn on the axis
        cmd(Nothing, conn, "SH$(axis);")

        position_mm = round(Int64, 0.5 * COUNTS_PER_MM)

        # If the lower limit is triggered, move forward off of switch
        while iszero(cmd(Float64, conn, "MG _LR$(axis)"))
            cmd(Nothing, conn, "PR$(axis)=$(position_mm); BG$(axis);")
            motion_complete(conn, string(axis))
        end

        # Enable axis, set relative position, and begin motion
        cmd(Nothing, conn, "PR$(axis)=-999999999; BG$(axis);")

        # Wait for motion to complete, then disable
        motion_complete(conn, string(axis))
        cmd(Nothing, conn, "MO$(axis);")
    catch
        throw(Gclib.GCLibError(cmd(conn, "TC1")))
    end
end

function set_current_position(conn::GCon, axis::Char, position::Float64)
    @info "Setting current position axis $(axis): $(position)"
    try
        position_mm = round(Int64, position * COUNTS_PER_MM)
        cmd(Nothing, conn, "DP$(axis)=$(position_mm);")
    catch
        throw(Gclib.GCLibError(cmd(conn, "TC1")))
    end
end

# Hsm.on_entry!(sm, :Waiting) do
# end

# Receive properties
Hsm.on_event!(sm, :Top, :address) do payload
    event_info = EventMessage(payload, initialize=false)
    sm.address = getargument(String, event_info)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Waiting, :Connect) do payload
    try
    sm.connection = GCon(sm.address)
    catch e
        @error "Failed to connect to Galil controller at $(sm.address): $(e)"
        Hsm.transition!(sm, :Error)
        return Hsm.Handled
    end
    @info "Connected to Galil controller at $(sm.address)"
    Hsm.transition!(sm, :Connected)
    return Hsm.Handled
end


Hsm.on_entry!(sm, :Connected) do
    return
end

Hsm.on_exit!(sm, :Connected) do
    if sm.connection !== nothing
        @info "Disconnecting from Galil controller at $(sm.address)"
        close(sm.connection)
        sm.connection = nothing
    end
    return
end

Hsm.on_event!(sm, :Connected, :StopAllAxes) do payload
    @info "Stopping all axes"
    if sm.connection !== nothing
        cmd(Nothing, sm.connection, "ST")
        # Wait for all axes to stop
        for axis in 'A':'H'
            motion_complete(sm.connection, string(axis))
        end
    end
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :MoveAxisA) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    move_axis(sm.connection, 'A', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :MoveAxisB) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    move_axis(sm.connection, 'B', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :MoveAxisC) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    move_axis(sm.connection, 'C', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :MoveAxisD) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    move_axis(sm.connection, 'D', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :MoveAxisE) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    move_axis(sm.connection, 'E', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :MoveAxisF) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    move_axis(sm.connection, 'F', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :MoveAxisG) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    move_axis(sm.connection, 'G', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :MoveAxisH) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    move_axis(sm.connection, 'H', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :HomeAxisA) do payload
    home_axis(sm.connection, 'A')
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :HomeAxisB) do payload
    home_axis(sm.connection, 'B')
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :HomeAxisC) do payload
    home_axis(sm.connection, 'C')
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :HomeAxisD) do payload
    home_axis(sm.connection, 'D')
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :HomeAxisE) do payload
    home_axis(sm.connection, 'E')
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :HomeAxisF) do payload
    home_axis(sm.connection, 'F')
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :HomeAxisG) do payload
    home_axis(sm.connection, 'G')
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :HomeAxisH) do payload
    home_axis(sm.connection, 'H')
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :CurrentPositionAxisA) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    set_current_position(sm.connection, 'A', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :CurrentPositionAxisB) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    set_current_position(sm.connection, 'B', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :CurrentPositionAxisC) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    set_current_position(sm.connection, 'C', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :CurrentPositionAxisD) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    set_current_position(sm.connection, 'D', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :CurrentPositionAxisE) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    set_current_position(sm.connection, 'E', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :CurrentPositionAxisF) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    set_current_position(sm.connection, 'F', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :CurrentPositionAxisG) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    set_current_position(sm.connection, 'G', position)
    return Hsm.Handled
end

Hsm.on_event!(sm, :Connected, :CurrentPositionAxisH) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    set_current_position(sm.connection, 'H', position)
    return Hsm.Handled
end

Hsm.on_exit!(sm, :Connected) do
    return
end


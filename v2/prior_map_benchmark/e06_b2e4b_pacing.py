"""Integer wall schedule for immutable recorded sensor timestamps."""
RATES={'HALF':(1,2),'ONE':(1,1),'DOUBLE':(2,1)}
DEADLINES_MS=(50,100,200,250,500)
def target_ns(t0,first,arrival,profile):
    num,den=RATES[profile]
    assert arrival>=first
    return t0+(arrival-first)*den//num
def deadline_counts(epochs,deadlines=DEADLINES_MS):
    # epochs is a sequence of (class, release-to-output ms or None). Missing is not timed.
    out={}
    for d in deadlines:
        matched=sum(t is not None and t<=d for _,t in epochs)
        correct=sum(c=='correct' and t is not None and t<=d for c,t in epochs)
        danger=sum(c=='danger' and t is not None and t<=d for c,t in epochs)
        out[str(d)]={'expected':len(epochs),'matched':matched,'correct':correct,'danger':danger,'not_timely_correct':len(epochs)-correct}
    return out

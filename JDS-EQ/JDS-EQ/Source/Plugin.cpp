#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_dsp/juce_dsp.h>
using namespace juce;

// id, nombre, min, max, inicial, punto medio, columna, fila, color
struct Knob { const char* id; const char* name; float lo, hi, def, mid; int col, row; uint32 colour; };
static const Knob knobs[] = {
 {"in","Entrada dB",-18,18,0,0,0,0,0xffeeeeee}, {"hpf","HPF Hz",16,350,70,120,0,1,0xffeeeeee}, {"lpf","LPF Hz",3000,12000,12000,6000,0,2,0xffeeeeee},
 {"lfg","LF dB",-15,15,0,0,1,0,0xff222222}, {"lff","LF Hz",30,450,100,150,1,1,0xff222222},
 {"lmg","LMF dB",-15,15,0,0,2,0,0xff2563c9}, {"lmf","LMF Hz",200,2500,800,800,2,1,0xff2563c9}, {"lmq","LMF Q",0.5f,3,1,1.2f,2,2,0xff2563c9},
 {"hmg","HMF dB",-15,15,0,0,3,0,0xff23804a}, {"hmf","HMF Hz",600,7000,2500,2500,3,1,0xff23804a}, {"hmq","HMF Q",0.5f,3,1,1.2f,3,2,0xff23804a},
 {"hfg","HF dB",-15,15,0,0,4,0,0xffb8322a}, {"hff","HF Hz",1500,16000,8000,6000,4,1,0xffb8322a},
 {"rat","Ratio",1,20,1,4,5,0,0xffeeeeee}, {"cth","Umbral comp",-20,10,10,0,5,1,0xffeeeeee}, {"crl","Release comp s",0.1f,4,0.4f,0.8f,5,2,0xffeeeeee},
 {"gth","Umbral gate",-30,10,-30,0,6,0,0xff23804a}, {"rng","Rango dB",0,40,0,0,6,1,0xff23804a}, {"grl","Release gate s",0.1f,4,0.4f,0.8f,6,2,0xff23804a},
 {"out","Salida dB",-18,18,0,0,7,0,0xffc99a22}};

struct Sw { const char* id; const char* name; bool def; int col, row; };
static const Sw switches[] = {
 {"phase","FASE",false,0,0}, {"hpon","HPF",false,0,1}, {"lpon","LPF",false,0,2}, {"split","SPLIT",false,0,3},
 {"lfbell","LF BELL",false,1,0}, {"eqbyp","EQ BYPASS",false,2,0}, {"sc","EQ > SIDECHAIN",false,3,0}, {"hfbell","HF BELL",false,4,0},
 {"cfast","COMP F.ATK",false,5,0}, {"dynbyp","DYN BYPASS",false,5,1}, {"chout","DYN CH OUT",false,5,2},
 {"gate","GATE",false,6,0}, {"gfast","GATE F.ATK",false,6,1}, {"analog","ANALOG",true,7,0}};

static AudioProcessorValueTreeState::ParameterLayout layout()
{
    AudioProcessorValueTreeState::ParameterLayout l;
    for (auto& k : knobs) {
        NormalisableRange<float> r (k.lo, k.hi, 0.01f);
        if (k.mid > k.lo) r.setSkewForCentre (k.mid);
        l.add (std::make_unique<AudioParameterFloat> (ParameterID { k.id, 1 }, k.name, r, k.def));
    }
    for (auto& s : switches)
        l.add (std::make_unique<AudioParameterBool> (ParameterID { s.id, 1 }, s.name, s.def));
    return l;
}

struct JdsEq : AudioProcessor
{
    AudioProcessorValueTreeState state { *this, nullptr, "JDSEQ", layout() };
    std::atomic<float> inPk { 0 }, outPk { 0 }, compGr { 0 }, gateGr { 0 };
    using Filter = dsp::IIR::Filter<float>;
    using C = dsp::IIR::ArrayCoefficients<float>;
    Filter f[2][7];   // hp1, hp2, lp, lf, lmf, hmf, hf
    double sr = 44100;
    float level = 0, comp = 0, gate = 0;

    JdsEq() : AudioProcessor (BusesProperties().withInput ("In", AudioChannelSet::stereo())
                                               .withOutput ("Out", AudioChannelSet::stereo())) {}
    float p (const char* id) const { return state.getRawParameterValue (id)->load(); }
    bool on (const char* id) const { return p (id) > 0.5f; }

    bool isBusesLayoutSupported (const BusesLayout& b) const override {
        auto o = b.getMainOutputChannelSet();
        return o == b.getMainInputChannelSet() && (o == AudioChannelSet::mono() || o == AudioChannelSet::stereo());
    }
    void prepareToPlay (double rate, int) override {
        sr = rate; level = comp = gate = 0; update();
        for (auto& ch : f) for (auto& x : ch) x.reset();
    }
    void releaseResources() override {}

    void update() {
        auto hz = [this] (float v) { return jmin (v, (float) sr * 0.45f); };
        auto g = [this] (const char* id) { return Decibels::decibelsToGain (p (id)); };
        for (auto& c : f) {
            *c[0].coefficients = C::makeFirstOrderHighPass (sr, hz (p ("hpf")));
            *c[1].coefficients = C::makeHighPass (sr, hz (p ("hpf")), 1.0f);
            *c[2].coefficients = C::makeLowPass (sr, hz (p ("lpf")), 0.707f);
            *c[3].coefficients = on ("lfbell") ? C::makePeakFilter (sr, hz (p ("lff")), 0.8f, g ("lfg"))
                                               : C::makeLowShelf (sr, hz (p ("lff")), 0.707f, g ("lfg"));
            *c[4].coefficients = C::makePeakFilter (sr, hz (p ("lmf")), p ("lmq"), g ("lmg"));
            *c[5].coefficients = C::makePeakFilter (sr, hz (p ("hmf")), p ("hmq"), g ("hmg"));
            *c[6].coefficients = on ("hfbell") ? C::makePeakFilter (sr, hz (p ("hff")), 0.8f, g ("hfg"))
                                               : C::makeHighShelf (sr, hz (p ("hff")), 0.707f, g ("hfg"));
        }
    }

    void processBlock (AudioBuffer<float>& buf, MidiBuffer&) override {
        ScopedNoDenormals noDenormals;
        update();
        const int n = buf.getNumChannels() < 2 ? 1 : 2;
        const bool hp = on ("hpon"), lp = on ("lpon"), split = on ("split"), eqOn = ! on ("eqbyp"),
                   sc = on ("sc"), dyn = ! on ("dynbyp"), post = on ("chout"), isGate = on ("gate"), analog = on ("analog");
        const float inG = Decibels::decibelsToGain (p ("in")) * (on ("phase") ? -1.0f : 1.0f),
                    outG = Decibels::decibelsToGain (p ("out"));
        // referencia: 0 en el panel = -18 dBFS
        const float cT = p ("cth") - 18.0f, slope = 1.0f - 1.0f / (p ("rat") >= 19.9f ? 1000.0f : p ("rat")),
                    gT = p ("gth") - 18.0f, range = p ("rng"), makeup = -cT * slope * 0.5f;
        auto coef = [this] (float sec) { return std::exp (-1.0f / (float) (sec * sr)); };
        const float cAtt = coef (on ("cfast") ? 0.001f : 0.015f), cRel = coef (p ("crl") / 3.0f),
                    gAtt = coef (on ("gfast") ? 0.0001f : 0.0015f), gRel = coef (p ("grl") / 3.0f),
                    detRel = coef (0.01f);
        float ip = 0, op = 0, cMax = 0, gMax = 0;

        auto filters = [&] (int c, float x) {
            if (hp) x = f[c][1].processSample (f[c][0].processSample (x));
            if (lp) x = f[c][2].processSample (x);
            return x;
        };
        auto eq = [&] (int c, float x) {
            if (! split) x = filters (c, x);
            if (eqOn) for (int b = 3; b < 7; ++b) x = f[c][b].processSample (x);
            return x;
        };

        for (int i = 0; i < buf.getNumSamples(); ++i) {
            float s[2] {}, key[2] {}, peak = 0;
            for (int c = 0; c < n; ++c) {
                s[c] = buf.getSample (c, i) * inG;
                ip = jmax (ip, std::abs (s[c]));
                if (split) s[c] = filters (c, s[c]);
                if (sc) key[c] = eq (c, s[c]);
                else { if (post) s[c] = eq (c, s[c]); key[c] = s[c]; }
                peak = jmax (peak, std::abs (key[c]));
            }
            float gain = 1.0f;
            if (dyn) {
                level = jmax (peak, level * detRel);
                const float db = Decibels::gainToDecibels (level);
                const float cWant = jmax (0.0f, db - cT) * slope;
                comp = cWant + (comp - cWant) * (cWant > comp ? cAtt : cRel);
                const float under = jmax (0.0f, gT - db);
                const float gWant = jmin (range, isGate ? under * 20.0f : under);
                gate = gWant + (gate - gWant) * (gWant < gate ? gAtt : gRel);
                gain = Decibels::decibelsToGain (makeup - comp - gate);
                cMax = jmax (cMax, comp); gMax = jmax (gMax, gate);
            }
            for (int c = 0; c < n; ++c) {
                float y = s[c] * gain;
                if (! sc && ! post) y = eq (c, y);
                if (analog) y = std::tanh (y * 0.5f) * 2.0f;
                y *= outG;
                op = jmax (op, std::abs (y));
                buf.setSample (c, i, y);
            }
        }
        inPk = ip; outPk = op; compGr = cMax; gateGr = gMax;
    }

    AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }
    const String getName() const override { return "JDS EQ"; }
    bool acceptsMidi() const override { return false; }
    bool producesMidi() const override { return false; }
    double getTailLengthSeconds() const override { return 0; }
    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram (int) override {}
    const String getProgramName (int) override { return {}; }
    void changeProgramName (int, const String&) override {}
    void getStateInformation (MemoryBlock& d) override {
        if (auto x = state.copyState().createXml()) copyXmlToBinary (*x, d);
    }
    void setStateInformation (const void* d, int size) override {
        if (auto x = getXmlFromBinary (d, size)) state.replaceState (ValueTree::fromXml (*x));
    }
};

struct Look : LookAndFeel_V4
{
    Look() {
        setColour (Slider::textBoxTextColourId, Colour (0xff221a05));
        setColour (Slider::textBoxOutlineColourId, Colours::transparentBlack);
    }
    void drawRotarySlider (Graphics& g, int x, int y, int w, int h, float pos, float a0, float a1, Slider& s) override {
        auto r = Rectangle<int> (x, y, w, h).toFloat().withSizeKeepingCentre ((float) jmin (w, h), (float) jmin (w, h)).reduced (4);
        const float a = a0 + pos * (a1 - a0), rad = r.getWidth() * 0.5f;
        Path arc; arc.addCentredArc (r.getCentreX(), r.getCentreY(), rad, rad, 0, a0, a, true);
        g.setColour (Colour (0xff3a2b05)); g.strokePath (arc, PathStrokeType (3));
        g.setColour (Colour (0xff17130a)); g.fillEllipse (r.reduced (5));
        const auto cap = s.findColour (Slider::rotarySliderFillColourId);
        g.setColour (cap); g.fillEllipse (r.reduced (10));
        Path tick; tick.addRoundedRectangle (-1.5f, -rad + 6, 3, rad * 0.55f, 1.5f);
        g.setColour (cap.getBrightness() > 0.7f ? Colours::black : Colours::white);
        g.fillPath (tick, AffineTransform::rotation (a).translated (r.getCentreX(), r.getCentreY()));
    }
    void drawToggleButton (Graphics& g, ToggleButton& b, bool, bool) override {
        auto r = b.getLocalBounds().toFloat().reduced (2);
        g.setColour (b.getToggleState() ? Colour (0xff17130a) : Colour (0x33000000)); g.fillRoundedRectangle (r, 4);
        g.setColour (b.getToggleState() ? Colour (0xffffd75a) : Colour (0xff221a05));
        g.setFont (FontOptions (12.0f, Font::bold)); g.drawText (b.getButtonText(), r, Justification::centred);
    }
};

struct Editor : AudioProcessorEditor, private Timer
{
    static constexpr int W = 110;
    JdsEq& proc; Look look;
    OwnedArray<Slider> sliders; OwnedArray<ToggleButton> buttons;
    OwnedArray<AudioProcessorValueTreeState::SliderAttachment> sa;
    OwnedArray<AudioProcessorValueTreeState::ButtonAttachment> ba;
    float meter[4] {};

    Editor (JdsEq& p) : AudioProcessorEditor (p), proc (p) {
        setLookAndFeel (&look);
        for (auto& k : knobs) {
            auto* s = sliders.add (new Slider (Slider::RotaryHorizontalVerticalDrag, Slider::TextBoxBelow));
            s->setColour (Slider::rotarySliderFillColourId, Colour (k.colour));
            addAndMakeVisible (s);
            sa.add (new AudioProcessorValueTreeState::SliderAttachment (p.state, k.id, *s));
            s->setNumDecimalPlacesToDisplay (k.hi > 100 ? 0 : 1);
            s->setDoubleClickReturnValue (true, k.def);
            s->setBounds (k.col * W + 10, 80 + k.row * 110, 90, 90);
        }
        for (auto& w : switches) {
            auto* b = buttons.add (new ToggleButton (w.name));
            addAndMakeVisible (b);
            ba.add (new AudioProcessorValueTreeState::ButtonAttachment (p.state, w.id, *b));
            b->setBounds (w.col * W + 5, 410 + w.row * 28, 100, 26);
        }
        setSize (W * 8, 560);
        startTimerHz (30);
    }
    ~Editor() override { setLookAndFeel (nullptr); }

    void timerCallback() override {
        const float v[4] = { jmap (Decibels::gainToDecibels (proc.inPk.load()), -48.0f, 0.0f, 0.0f, 1.0f),
                             jmap (Decibels::gainToDecibels (proc.outPk.load()), -48.0f, 0.0f, 0.0f, 1.0f),
                             proc.compGr / 20.0f, proc.gateGr / 40.0f };
        for (int i = 0; i < 4; ++i) meter[i] = jmax (jlimit (0.0f, 1.0f, v[i]), meter[i] * 0.85f);
        repaint();
    }
    void paint (Graphics& g) override {
        g.setGradientFill (ColourGradient (Colour (0xfff6dc7a), 0, 0, Colour (0xffa87a18), (float) getWidth(), (float) getHeight(), false));
        g.fillAll();
        g.setColour (Colour (0xff221a05));
        g.setFont (FontOptions (30.0f, Font::bold)); g.drawText ("JDS EQ", 16, 6, 200, 36, Justification::left);
        static const char* titles[] = { "FILTROS", "LF", "LMF", "HMF", "HF", "COMPRESOR", "GATE / EXP", "SALIDA" };
        static const char* mn[] = { "IN", "OUT", "COMP", "GATE" };
        g.setFont (FontOptions (13.0f, Font::bold));
        for (int c = 0; c < 8; ++c) {
            g.drawText (titles[c], c * W, 48, W, 18, Justification::centred);
            if (c) g.fillRect (c * W, 50, 1, 500);
        }
        g.setFont (FontOptions (11.0f));
        for (auto& k : knobs) g.drawText (k.name, k.col * W, 68 + k.row * 110, W, 14, Justification::centred);
        for (int i = 0; i < 4; ++i) {
            const int x = 7 * W + 8 + i * 25;
            g.setColour (Colour (0xff17130a)); g.fillRect (x, 200, 18, 180);
            const int h = roundToInt (meter[i] * 180);
            g.setColour (i < 2 ? Colour (0xff3ddc5a) : Colour (0xffffa020));
            g.fillRect (x, i < 2 ? 380 - h : 200, 18, h);
            g.setColour (Colour (0xff221a05)); g.drawText (mn[i], x - 5, 383, 28, 14, Justification::centred);
        }
    }
};
AudioProcessorEditor* JdsEq::createEditor() { return new Editor (*this); }
AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new JdsEq(); }

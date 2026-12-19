# What was said to smabo, recorded by the phone (/speech/audio).
string id      # set: the LLM asks for the text; answer on /speech/recognized with the same id
               # empty: only sent out, no answer is needed
uint8[] data   # a WAV file (16 kHz, mono)

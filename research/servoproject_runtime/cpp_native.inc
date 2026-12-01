/* Same translation unit as the static C++ controller ownership seam.
 * Communication.cpp itself is compiled unchanged. Only complete, validated
 * request frames enter it; the shared-bus arbiter owns foreign reply bytes.
 */
static Communication *source_parser;
const uint8_t *sp_native_rx;
uint8_t *sp_native_tx;
unsigned sp_native_rx_count,sp_native_rx_at,sp_native_tx_count,sp_native_tx_limit;
bool sp_native_io_error;

extern "C" void sp_native_reset(uint8_t node)
{
    communication->onComIdleEvent();
    communication->nodeNr=node;
    source_parser=placed<Communication>(SerialComOptimizer());
    source_parser->addCommunicationNode(std::unique_ptr<CommunicationNode>(communication));
    sp_native_rx_count=sp_native_rx_at=sp_native_tx_count=0;
}

extern "C" int sp_native_exchange(const uint8_t *request,unsigned count,uint8_t *reply,unsigned capacity)
{
    if(!source_parser || count<4 || count>128 || request[0]<1 || request[0]>253 || request[2]+3u!=count)return -1;
    unsigned sum=0,expected=1;
    for(unsigned i=0;i<count;i++)sum+=request[i];
    if(sum&255u)return -1;
    // The original parser has a fixed100-command reply queue. The advertised
    // HD envelope is narrower: request128/reply96; a full bank fits115/81.
    for(unsigned i=3;i<count;){
        unsigned command=request[i++];
        if(command<16){if(i==count)return -1;i++;}
        else if(command>=64 && command<80){if(count-i<2)return -1;i+=2;}
        else if(command>=128 && command<144)expected+=2;
        else if(command>=192 && command<208)expected+=3;
        else return -1; // dedicated mode-control frame belongs to outer arbiter
    }
    if(expected>96 || capacity<expected)return -1;
    sp_native_rx=request;sp_native_rx_count=count;sp_native_rx_at=0;
    sp_native_tx=reply;sp_native_tx_limit=capacity;sp_native_tx_count=0;sp_native_io_error=false;
    // Whole-request availability reproduces the actual original parser's
    // buffered receive/send ordering, including mixed old/new writable fields.
    // No bytes leave UART before the entire valid request has been consumed.
    unsigned budget=count*4+expected*3+32;
    do {
        source_parser->run();
        if(sp_native_io_error || !--budget){
            sp_cpp_idle(nullptr);
            // Do not resume a partially consumed frame through idle polling
            // with a caller-owned reply buffer. Explicit reset is required.
            source_parser=nullptr;
            return -1;
        }
    }while(sp_native_rx_at<sp_native_rx_count || source_parser->communicationState || source_parser->sendCommunicationState);
    return (int)sp_native_tx_count;
}

extern "C" void sp_native_poll_idle(void)
{
    if(!source_parser)return;
    sp_native_rx_count=sp_native_rx_at=0;
    source_parser->run(); // unchanged100ms source communication idle behavior
}

`timescale 1ns / 1ps


module encrypt_top#(
        parameter [7:0]  FPGA_IP_1           = 192,
        parameter [7:0]  FPGA_IP_2           = 168,
        parameter [7:0]  FPGA_IP_3           = 10,
        parameter [7:0]  FPGA_IP_4           = 3,
        parameter [7:0]  HOST_IP_1           = 192,
        parameter [7:0]  HOST_IP_2           = 168,
        parameter [7:0]  HOST_IP_3           = 10,
        parameter [7:0]  HOST_IP_4           = 4,
        parameter [15:0] FPGA_PORT           = 17767,
        parameter [15:0] HOST_PORT           = 17767,
        parameter [47:0] FPGA_MAC            = 48'he86a64e7e831,
        parameter [47:0] HOST_MAC            = 48'h9C53223FC612,
        parameter [15:0] HEADER_CHECKSUM     = 16'h65b3
    )(
        input        CLK,
        input        RST_N,
        input        i_key_start,
        
        // Microphone
        output       M_CLK,
        input        M_DATA,
        output       M_LRSEL,
        
        output       ETH_MDC,
        inout        ETH_MDIO,
        output       ETH_RSTN,
        inout        ETH_CRSDV,
        input        ETH_RXERR,
        inout [1:0]  ETH_RXD,
        output       ETH_TXEN,   
        output [1:0] ETH_TXD,
        output       ETH_REFCLK,
        input        ETH_INTN,
        
        input  [7:0]   switch,
        output [3:0]    LED,
        
        output  wire     AUD_PWM,
        output  logic    AUD_SD    
    );

    localparam       WORD_BYTES              = 16;

    logic rst;
     
    rst_gen rst_gen_i(
        .clk_in     ( CLK ),
        .rst_in     ( ~RST_N ),
        .rst_out    ( rst )
    );
    
    logic eth_clk;
    logic eth_rst;

    // Boot Mode config
    // Mode 111
    assign ETH_CRSDV  = (eth_rst) ? 1 : 1'bz;
    assign ETH_RXD[0] = (eth_rst) ? 1 : 1'bz;
    assign ETH_RXD[1] = (eth_rst) ? 1 : 1'bz;

    // No mdio interface
    assign ETH_MDC = 0;
    
//-----------------------------------------------------------
//  Generare ceas 50Mhz
//-----------------------------------------------------------
      
   eth_rst_gen eth_rst_gen_i(
     .clk           ( CLK ),
     .rst           ( rst ),
     .eth_clk_out   ( eth_clk ),
     .eth_rst_out   ( eth_rst ),
     .ETH_REFCLK    ( ETH_REFCLK ),
     .ETH_RSTN      ( ETH_RSTN )
    );
    
   wire [31:0]      r_mic_sample_data;
   wire             r_mic_sample_valid;
   wire             r_mic_sample_ready;  
   wire             m_axis_fifo_cr_in_tready;
//-----------------------------------------------------------
//  Microfon -> CIC Compiler -> 32 bits
//-----------------------------------------------------------
      
    pdm_microphone#(
        .INPUT_FREQ         (50_000_000),
        .PDM_FREQ           (2_400_000) // ~ 2.4Mhz out
    ) pdm_microphone_i (
        .clk                (eth_clk),
        .rst                (eth_rst),

        .mic_data           (r_mic_sample_data),
        .mic_data_valid     (r_mic_sample_valid ),
        // NEVER stall the microphone: every PDM bit must reach the CIC.
        // (was: r_mic_sample_ready && m_axis_fifo_cr_in_tready -> each time the AES
        //  was busy, PDM bits were skipped = loud broadband hiss)
        .mic_data_ready     (1'b1),

        .M_CLK              (M_CLK),
        .M_DATA             (M_DATA),
        .M_LRSEL            (M_LRSEL)
    );
    
//-----------------------------------------------------------
//  WIDTH CONVERTER 32 -> 128 ----> FIFO
//-----------------------------------------------------------
             
    wire            m_axis_tvalid;
    wire            m_axis_tready;
    wire [127:0]    m_axis_tdata; 
  
    
    axis_dwidth_converter_0 WIDTH_CONVERT_32_128 (
        .aclk               ( eth_clk ),                            // input wire aclk
        .aresetn            ( ~eth_rst ),                           // input wire aresetn
        .s_axis_tvalid      ( r_mic_sample_valid ),                 // input wire s_axis_tvalid
                                                                    // (the FIFO below absorbs the AES stalls)
        .s_axis_tready      ( r_mic_sample_ready ),                 // output wire s_axis_tready
        .s_axis_tdata       ( r_mic_sample_data ),                  // input wire [31 : 0] s_axis_tdata
        .m_axis_tvalid      ( m_axis_tvalid ),                      // output wire m_axis_tvalid
        .m_axis_tready      ( m_axis_tready ),                      // input wire m_axis_tready
        .m_axis_tdata       ( m_axis_tdata )                        // output wire [127 : 0] m_axis_tdata
    );
    
    wire            m_axis_fifo_cr_in_tvalid;
    wire [127:0]    m_axis_fifo_cr_in_tdata;         
   
    wire            m_axis_fifo_cr_in_tlast;
    
    axis_data_fifo_0 AXIS_FIFO_128 (
        .s_axis_aresetn     ( ~eth_rst ),                   // input wire s_axis_aresetn
        .s_axis_aclk        ( eth_clk ),                    // input wire s_axis_aclk

        .s_axis_tvalid      ( m_axis_tvalid ),              // input wire s_axis_tvalid
        .s_axis_tready      ( m_axis_tready ),              // output wire s_axis_tready
        .s_axis_tdata       ( m_axis_tdata ),               // input wire [127 : 0] s_axis_tdata

        .m_axis_tvalid      ( m_axis_fifo_cr_in_tvalid ),   // output wire m_axis_tvalid
        .m_axis_tready      ( m_axis_fifo_cr_in_tready ),   // input wire m_axis_tready
        .m_axis_tdata       ( m_axis_fifo_cr_in_tdata )     // output wire [127 : 0] m_axis_tdata
    );
    
//-----------------------------------------------------------
//  Generare pachete pentru test pe Ethernet
//-----------------------------------------------------------
  
//    wire                r_enable_test_module;        
//    wire    [127:0]     m_test_tdata;
//    wire                m_test_tvalid;
    
//    test_packet u_test_packet (
//        .clk                (eth_clk),
//        .rst                (eth_rst),
//        .enable             (r_enable_test_module),
//        .m_tdata            (m_test_tdata),
//        .m_tvalid           (m_test_tvalid),
//        .m_tlast            (m_tlast),
//        .m_tready           (r_aes_input_ready)
//    );

    
//    assign r_enable_test_module = 1'b1;
    
 
//-----------------------------------------------------------
//  Generare semnal TLAST
//-----------------------------------------------------------

    logic   [3:0]       aes_packet_counter;
   
    assign m_axis_fifo_cr_in_tlast = m_axis_fifo_cr_in_tvalid && (aes_packet_counter == 4'd15);

    always_ff @(posedge eth_clk) begin
        if (eth_rst) begin
            aes_packet_counter <= 4'd0;
        end
        else if (m_axis_fifo_cr_in_tvalid && m_axis_fifo_cr_in_tready) begin
            if (aes_packet_counter == 4'd15)
                aes_packet_counter <= 4'd0;
            else
                aes_packet_counter <= aes_packet_counter + 1'b1;
        end
    end

//-----------------------------------------------------------
//  Debouncer buton start
//-----------------------------------------------------------

    wire r_key_start_debounce;

    debouncer Debouncer(
        .i_clk  (eth_clk),
        .i_pb   (i_key_start),
        .o_pb   (r_key_start_debounce)
    );

//-----------------------------------------------------------
//  CRIPTARE CU AES ECB 256
//-----------------------------------------------------------
      
    wire [127:0]    m_axis_aes_cr_out_tdata;
    wire            m_axis_aes_cr_out_tvalid; 
    wire            m_axis_aes_cr_out_tlast;
    wire            m_axis_aes_cr_out_tready;
  
    wire [127:0]    m_axis_aes_dc_in_tdata;
    wire [127:0]    m_axis_aes_dc_in_tdata_switched;
    wire            m_axis_aes_dc_in_tvalid; 
    wire            m_axis_aes_dc_in_tlast;
    wire            m_axis_aes_dc_in_tready; 

    wire [127:0]    m_axis_aes_dc_out_tdata;
    wire            m_axis_aes_dc_out_tvalid; 
    wire            m_axis_aes_dc_out_tlast;
    wire            m_axis_aes_dc_out_tready; 
    wire            r_TAG_ok;
    AES_GCM AES(
        .i_clk              (eth_clk),
        .i_reset            (eth_rst),
        
        .i_start_config     (r_key_start_debounce),
        .i_key_in           (256'h000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f),
        .i_AAD_in           (128'd0),
        .i_IV_in            ( 96'h000102030405),       
        
        //CR IN
        .i_cr_tdata        (m_axis_fifo_cr_in_tdata),
        .i_cr_tvalid       (m_axis_fifo_cr_in_tvalid),
        .o_cr_tready       (m_axis_fifo_cr_in_tready),
        .i_cr_tlast        (m_axis_fifo_cr_in_tlast),

        //CR OUT       
        .o_cr_tdata        (m_axis_aes_cr_out_tdata),
        .o_cr_tvalid       (m_axis_aes_cr_out_tvalid),
        .i_cr_tready       (m_axis_aes_cr_out_tready),
        .o_cr_tlast        (m_axis_aes_cr_out_tlast),

        //DC IN
        .i_dc_tdata         (m_axis_aes_dc_in_tdata_switched),
        .i_dc_tvalid        (m_axis_aes_dc_in_tvalid),
        .o_dc_tready        (m_axis_aes_dc_in_tready),
        .i_dc_tlast         (m_axis_aes_dc_in_tlast),      

        //DC OUT                                             
        .o_dc_tdata         (m_axis_aes_dc_out_tdata), 
        .o_dc_tvalid        (m_axis_aes_dc_out_tvalid),
        .i_dc_tready        (m_axis_aes_dc_out_tready),
        .o_dc_tlast         (m_axis_aes_dc_out_tlast),

        .o_TAG_OK           (r_TAG_ok)
    );
    
    

//-----------------------------------------------------------
//  Endian Switch + ETH TX
//-----------------------------------------------------------
    // TUSER = lenght packet
    // 18 block of 128 bits
    //  ______________________________
    // |   IV   |  16 * CT     | TAG  |
    //  
    logic [11:0]                  m_axis_aes_cr_out_tuser = 12'd18;
    wire  [WORD_BYTES*8-1:0]      m_axis_aes_switched_tdata;

    endian_switch #( .BYTE_SIZE(8), .INPUT_BYTES(WORD_BYTES) ) endian_switch_data ( .in(m_axis_aes_cr_out_tdata), .out(m_axis_aes_switched_tdata) );

    

    localparam		HOST_IP = {HOST_IP_1,HOST_IP_2,HOST_IP_3,HOST_IP_4};
    localparam		FPGA_IP = {FPGA_IP_1,FPGA_IP_2,FPGA_IP_3,FPGA_IP_4};

    packet_gen#(
        .WORD_BYTES        ( WORD_BYTES ),
        .FPGA_MAC          ( FPGA_MAC ),   
        .HOST_MAC          ( HOST_MAC ),
        .FPGA_IP           ( FPGA_IP ),
        .HOST_IP           ( HOST_IP ),
        .FPGA_PORT         ( FPGA_PORT ),
        .HOST_PORT         ( HOST_PORT ),
        .HEADER_CHECKSUM   ( HEADER_CHECKSUM )
    ) packet_gen_i (
        .CLK                ( eth_clk),
        .RST                ( eth_rst),
        
        .S_AXIS_TDATA       ( m_axis_aes_switched_tdata ),
        .S_AXIS_TVALID      ( m_axis_aes_cr_out_tvalid ),
        .S_AXIS_TLAST       ( m_axis_aes_cr_out_tlast ),
        .S_AXIS_TREADY      ( m_axis_aes_cr_out_tready ),
        .S_AXIS_TUSER       ( m_axis_aes_cr_out_tuser ),
        
        .TX_EN              ( ETH_TXEN ),
        .TXD                ( ETH_TXD )
    );

//-----------------------------------------------------------
//  ETH RX
//-----------------------------------------------------------
         
    wire [127:0]    m00_axis_fifo_tdata;
    wire            m00_axis_fifo_tready;
    wire            m00_axis_fifo_valid;
    
   
    logic rx_err_partial, rx_err_ovf;

// For simulation 
// .FPGA_MAC (HOST_MAC),  - DST MAC
// .HOST_MAC (FPGA_MAC),  - SRC MAC

// For Synthesis 
// .FPGA_MAC (FPGA_MAC),  - DST MAC
// .HOST_MAC (HOST_MAC),  - SRC MAC
           
    packet_recv #(
        .FPGA_MAC       ( FPGA_MAC ), 
        .HOST_MAC       ( HOST_MAC ), 
        .FPGA_PORT      ( FPGA_PORT )
    ) packet_recv_i (
        .clk            ( eth_clk ), 
        .rst            ( eth_rst ),
        .RXD            ( ETH_RXD ), 
        .RXDV           ( ETH_CRSDV ),
        .m_axis_tdata   ( m_axis_aes_dc_in_tdata ),
        .m_axis_tvalid  ( m_axis_aes_dc_in_tvalid ),
        .m_axis_tready  ( m_axis_aes_dc_in_tready ),
        .m_axis_tlast   ( m_axis_aes_dc_in_tlast ), 
        .pkt_ok         ( ),
        .err_partial    ( rx_err_partial ),     // payload not a multiple of 16 bytes
        .err_overflow   ( rx_err_ovf )          // FIFO full, block dropped
    );        
                
    assign LED[0] = r_TAG_ok;
  
//------------------------------------------------------------------------------
//  WIDTH CONVERTER 8bit -> 128 bit ----> Endian Switch ----> FIFO
//------------------------------------------------------------------------------

    wire    [127:0]     m_axis_tdata_128b;
    wire                m_axis_tvalid_128b;
    wire                m_axis_tready_128b;
    wire    [31:0]      r_axis_wr_data_count;

    axis_data_fifo_128 AXIS_DATA_FIFO_128 (
        .s_axis_aresetn         (~eth_rst),                 // input wire s_axis_aresetn
        .s_axis_aclk            (eth_clk),                  // input wire s_axis_aclk

        .s_axis_tdata           (m_axis_aes_dc_out_tdata),  // input wire [127 : 0] s_axis_tdata
        .s_axis_tvalid          (m_axis_aes_dc_out_tvalid), // input wire s_axis_tvalid
        .s_axis_tready          (m_axis_aes_dc_out_tready), // output wire s_axis_tready
        
        .m_axis_tvalid          (m_axis_tvalid_128b),       // output wire m_axis_tvalid
        .m_axis_tready          (m_axis_tready_128b),       // input wire m_axis_tready
        .m_axis_tdata           (m_axis_tdata_128b),        // output wire [127 : 0] m_axis_tdata

        .axis_wr_data_count     (r_axis_wr_data_count)      // output wire [31 : 0] axis_wr_data_count
    );
        
    endian_switch #( .BYTE_SIZE(8), .INPUT_BYTES(WORD_BYTES) ) endian_switch_data_2 ( .in(m_axis_aes_dc_in_tdata), .out(m_axis_aes_dc_in_tdata_switched) );

        
    audio_jack_live u_jack (
                .clk                (eth_clk), 
                .rst                (eth_rst),
                .s_axis_tdata       (m_axis_tdata_128b), 
                .s_axis_tvalid      (m_axis_tvalid_128b), 
                .s_axis_tready      (m_axis_tready_128b),
                .fifo_level         (r_axis_wr_data_count),
                .gain_shift         (switch[4:0]), 
                .test_tone          (switch[7]),
                .word_order         (switch[6]), 
                .byte_swap          (1'b0),
                .filter_en          (switch[5]),
                .AUD_PWM            (AUD_PWM), 
                .AUD_SD             (AUD_SD),
                .fifo_underflow     (LED[1]), 
                .clip               (LED[2]), 
                .playing            (LED[3])
                
            );
    
   

endmodule